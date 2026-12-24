#pragma once
// Port of internal/authentication/native.go, using PSA instead of Go's crypto packages. PEM files are not supported.

#include <array>

#include <psa/crypto_types.h>

#include "internal/authentication/ecdh.h"

namespace tesla::authentication {

/// Implements the Session interface using the local crypto library.
class NativeSession : public Session {
 public:
  ~NativeSession() override;
  NativeSession() = default;
  NativeSession(const NativeSession &) = delete;
  NativeSession &operator=(const NativeSession &) = delete;

  std::pair<bytes, error> SessionInfoHMAC(ByteView id, ByteView challenge, ByteView encodedInfo) override;
  std::pair<Sealed, error> Encrypt(ByteView plaintext, ByteView associatedData) override;
  std::pair<bytes, error> Decrypt(ByteView nonce, ByteView ciphertext, ByteView associatedData, ByteView tag) override;
  ByteView LocalPublicBytes() const override { return this->localPublic; }
  std::unique_ptr<Hash> NewHMAC(const std::string &label) override;

  bytes subkey(ByteView label);

  psa_key_id_t gcm{0};
  bytes key;
  bytes localPublic;
};

class NativeECDHKey : public ECDHPrivateKey {
 public:
  ~NativeECDHKey() override;
  std::pair<std::shared_ptr<Session>, error> Exchange(ByteView publicBytes) override;
  ByteView PublicBytes() const override { return this->public_; }
  /// The private scalar, for UnmarshalECDHPrivateKey.
  bytes PrivateBytes() const;

 protected:
  friend std::pair<std::shared_ptr<NativeECDHKey>, error> NewECDHPrivateKey();
  friend std::shared_ptr<NativeECDHKey> UnmarshalECDHPrivateKey(ByteView privateScalar);
  std::pair<bytes, error> sharedSecret(ByteView publicBytes);
  error loadPublic();

  psa_key_id_t key_{0};
  std::array<uint8_t, 65> public_{};
};

std::pair<std::shared_ptr<NativeECDHKey>, error> NewECDHPrivateKey();
/// Returns nullptr if privateScalar is not a valid P-256 private key.
std::shared_ptr<NativeECDHKey> UnmarshalECDHPrivateKey(ByteView privateScalar);

}  // namespace tesla::authentication
