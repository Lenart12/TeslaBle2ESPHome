#pragma once
// Port of internal/authentication/verifier.go: the car's side of the protocol. Only the tests need it.
// HMAC and detached signing are not ported (see signer.h).

#include "internal/authentication/signer.h"

namespace tesla::authentication {

constexpr auto errCodeOk = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_NONE;
constexpr auto errCodeExpired = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_TIME_EXPIRED;

/// Includes the session info that lets the client resync.
class InvalidSignatureError : public Error {
 public:
  std::string String() const override { return errCodeString(this->Code); }
  static const void *TypeID() {
    static const char id = 0;
    return &id;
  }
  const void *As(const void *id) const override { return id == TypeID() ? this : nullptr; }
  universal::MessageFault_E Code;
  bytes EncodedInfo;
  bytes Tag;
};

struct SignedInfo {
  bytes encodedInfo, tag;
  error err;
};

/// Checks the authenticity of commands sent by a Signer.
class Verifier : public Peer {
 public:
  void AssignHandle(uint32_t handle) { this->handle = handle; }
  signatures::SessionInfo SessionInfo();
  SignedInfo SignedSessionInfo(ByteView challenge);
  error SetSessionInfo(ByteView challenge, universal::RoutableMessage *message);
  /// Returns the plaintext payload.
  std::pair<bytes, error> Verify(const universal::RoutableMessage &message);
  /// Encrypts a response in place.
  error Encrypt(universal::RoutableMessage *message, ByteView id, uint32_t counter);

  void rotateEpochIfNeeded(bool force);
  error signatureError(universal::MessageFault_E code, ByteView challenge);

  uint64_t window{0};
  uint32_t handle{0};

 protected:
  error verifySessionInfo_(const universal::RoutableMessage &message, const sessionInfo &info, ByteView epoch);
  std::pair<bytes, error> decrypt_(const universal::RoutableMessage &message, ByteView nonce, ByteView tag,
                                   metadata *meta);
};

std::pair<std::unique_ptr<Verifier>, error> NewVerifier(ECDHPrivateKey &privateKey, ByteView id,
                                                        universal::Domain domain, ByteView signerPublicBytes);

}  // namespace tesla::authentication
