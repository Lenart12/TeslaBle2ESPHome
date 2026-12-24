#pragma once
// Port of internal/authentication/signer.go. HMAC and detached signing are not ported: only the Fleet API uses them.
// Exporting and importing sessions isn't either, because there is no session cache.

#include "internal/authentication/ecdh.h"
#include "internal/authentication/peer.h"

namespace tesla::authentication {

/// Signers encrypt messages that are decrypted and verified by a designated Verifier. (Technically speaking, the name
/// is a misnomer since Signers use symmetric-key operations following ECDH key agreement.)
class Signer : public Peer {
 public:
  /// Returns the Verifer's public key encoded without point compression.
  ByteView RemotePublicKeyBytes() const { return this->verifierPublicBytes; }
  /// Allows the Signer to resync session state with a Verifier. A Verifier may include info in an authentication error
  /// message when the error may have resulted from a desync. The Signer can update its session info and then reattempt
  /// transmission.
  error UpdateSessionInfo(const signatures::SessionInfo &info);
  /// Like UpdateSessionInfo, but uses cryptographically verified session state.
  error UpdateSignedSessionInfo(ByteView challenge, ByteView encodedInfo, ByteView tag);

  /// Encrypt message's payload in-place. This method adds (authenticated) metadata to the message as well, including
  /// the provided expiration time.
  error Encrypt(universal::RoutableMessage *message, go::Duration expiresIn);
  /// Decrypt a Verifier message in place. Returns the anti-replay counter included in the message, which the client
  /// must verify increases monotonically for a given id or is inside of a sliding window.
  std::pair<uint32_t, error> Decrypt(universal::RoutableMessage *message, ByteView id);

  error encryptWithCounter(universal::RoutableMessage *message, go::Duration expiresIn, uint32_t counter);

  bytes verifierPublicBytes;
  uint32_t setTime{0};  // Transmission time (Verifier clock) of the last session info known to the Signer.

 protected:
  uint32_t expiresAt_(go::Duration expiresIn) const {
    return uint32_t((go::Now() + expiresIn - this->timeZero) / go::seconds(1));
  }
  void setIdentity_(Signatures_SignatureData *data) const;
};

using SignerResult = std::pair<std::unique_ptr<Signer>, error>;

/// Creates a Signer that sends authenticated messages to the Verifier named verifierName. In order to use this
/// function, the client needs to obtain verifierInfo from the Verifier.
SignerResult NewSigner(ECDHPrivateKey &privateKey, ByteView verifierName, const signatures::SessionInfo &verifierInfo);
/// Creates a Signer from encoded and cryptographically verified session info.
SignerResult NewAuthenticatedSigner(ECDHPrivateKey &privateKey, ByteView verifierName, ByteView challenge,
                                    ByteView encodedInfo, ByteView tag);

}  // namespace tesla::authentication
