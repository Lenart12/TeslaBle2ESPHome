#pragma once
// Port of internal/authentication/crypto.go

#include "internal/authentication/error.h"

namespace tesla::authentication {

constexpr char labelSessionInfo[] = "session info";

constexpr size_t epochIDLength = 16;
constexpr size_t nonceLength = 12;
constexpr size_t tagLength = 16;
constexpr uint32_t maxSecondsWithoutCounter = 30;
constexpr uint32_t windowSize = 32;

/// Raised when a remote peer provides an invalid public key.
extern const error ErrInvalidPublicKey;
/// Indicates the local peer tried to load an unsupported or malformed private key.
extern const error ErrInvalidPrivateKey;

/// hash.Hash. Sum() returns an empty result if the crypto library failed; hmacEqual() never accepts one.
class Hash {
 public:
  virtual ~Hash() = default;
  virtual void Write(ByteView data) = 0;
  virtual bytes Sum() = 0;
};

std::unique_ptr<Hash> newSHA256();
std::unique_ptr<Hash> newHMAC(ByteView key);
/// crypto/hmac.Equal: constant time.
bool hmacEqual(ByteView a, ByteView b);
error randRead(uint8_t *data, size_t size);

struct Sealed {
  bytes nonce, ciphertext, tag;
};

/// A Session allows encrypting/decrypting/authenticating data using a shared ECDH secret.
class Session {
 public:
  virtual ~Session() = default;
  /// Returns the session info HMAC tag for encodedInfo. The challenge is a Signer-provided anti-replay value.
  virtual std::pair<bytes, error> SessionInfoHMAC(ByteView id, ByteView challenge, ByteView encodedInfo) = 0;
  /// Encrypt plaintext and generate a tag that authenticates the ciphertext and associated data.
  virtual std::pair<Sealed, error> Encrypt(ByteView plaintext, ByteView associatedData) = 0;
  /// Authenticate a ciphertext and its associated data using the tag, then decrypt it.
  virtual std::pair<bytes, error> Decrypt(ByteView nonce, ByteView ciphertext, ByteView associatedData,
                                          ByteView tag) = 0;
  /// Return the encoded local public key.
  virtual ByteView LocalPublicBytes() const = 0;
  /// Returns a Hash that can be used as a KDF rooted in the shared secret.
  virtual std::unique_ptr<Hash> NewHMAC(const std::string &label) = 0;
};

extern go::Duration epochLength;  // variable instead of a constant to facilitate testing

/// Given the current time of some epoch, return the local time at which that epoch started.
inline go::Time epochStartTime(uint32_t epochTime) { return go::Now() - go::seconds(epochTime); }

}  // namespace tesla::authentication
