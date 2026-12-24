#pragma once
// Port of internal/authentication/ecdh.go. Schnorr signatures are not ported: only the Fleet API uses them.

#include "internal/authentication/crypto.h"

namespace tesla::authentication {

/// The length of the cryptographic key shared by a Signer and a Verifier.
constexpr size_t SharedKeySizeBytes = 16;

/// Represents a local private key.
class ECDHPrivateKey {
 public:
  virtual ~ECDHPrivateKey() = default;
  virtual std::pair<std::shared_ptr<Session>, error> Exchange(ByteView remotePublicBytes) = 0;
  virtual ByteView PublicBytes() const = 0;
};

}  // namespace tesla::authentication
