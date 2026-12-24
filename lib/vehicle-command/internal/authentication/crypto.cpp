#include "internal/authentication/crypto.h"

#include <psa/crypto.h>

// PSA reports a trimmed algorithm only at runtime, so refuse to build without the ones the protocol needs
#if !defined(PSA_WANT_ALG_ECDH) || !defined(PSA_WANT_ECC_SECP_R1_256) || !defined(PSA_WANT_ALG_SHA_1) || \
    !defined(PSA_WANT_ALG_SHA_256) || !defined(PSA_WANT_ALG_HMAC) || !defined(PSA_WANT_ALG_GCM) || \
    !defined(PSA_WANT_KEY_TYPE_AES)
#error "The build configuration removed a crypto algorithm that the Tesla protocol needs"
#endif
#ifndef MBEDTLS_THREADING_C
#error "MBEDTLS_THREADING_C is required, because several threads share PSA"
#endif

namespace tesla::authentication {

const error ErrInvalidPublicKey = newError(errCodeBadParameter, "invalid public key");
const error ErrInvalidPrivateKey = errors::New("invalid private key");

go::Duration epochLength = go::seconds(1 << 30);

namespace {

class SHA256 : public Hash {
 public:
  SHA256() { this->status_ = psa_hash_setup(&this->operation_, PSA_ALG_SHA_256); }
  ~SHA256() override { psa_hash_abort(&this->operation_); }
  void Write(ByteView data) override {
    if (this->status_ == PSA_SUCCESS && !data.empty())
      this->status_ = psa_hash_update(&this->operation_, data.data(), data.size());
  }
  bytes Sum() override {
    bytes out(PSA_HASH_LENGTH(PSA_ALG_SHA_256));
    size_t length;
    if (this->status_ == PSA_SUCCESS)
      this->status_ = psa_hash_finish(&this->operation_, out.data(), out.size(), &length);
    return this->status_ == PSA_SUCCESS ? out : bytes{};
  }

 protected:
  psa_hash_operation_t operation_ = PSA_HASH_OPERATION_INIT;
  psa_status_t status_;
};

class HMAC : public Hash {
 public:
  explicit HMAC(ByteView key) {
    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_HMAC);
    psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attr, ALG);
    this->status_ = psa_import_key(&attr, key.data(), key.size(), &this->key_);
    if (this->status_ == PSA_SUCCESS)
      this->status_ = psa_mac_sign_setup(&this->operation_, this->key_, ALG);
  }
  ~HMAC() override {
    psa_mac_abort(&this->operation_);
    psa_destroy_key(this->key_);
  }
  void Write(ByteView data) override {
    if (this->status_ == PSA_SUCCESS && !data.empty())
      this->status_ = psa_mac_update(&this->operation_, data.data(), data.size());
  }
  bytes Sum() override {
    bytes out(PSA_HASH_LENGTH(PSA_ALG_SHA_256));
    size_t length;
    if (this->status_ == PSA_SUCCESS)
      this->status_ = psa_mac_sign_finish(&this->operation_, out.data(), out.size(), &length);
    return this->status_ == PSA_SUCCESS ? out : bytes{};
  }

 protected:
  static constexpr psa_algorithm_t ALG = PSA_ALG_HMAC(PSA_ALG_SHA_256);
  psa_key_id_t key_{PSA_KEY_ID_NULL};
  psa_mac_operation_t operation_ = PSA_MAC_OPERATION_INIT;
  psa_status_t status_;
};

}  // namespace

std::unique_ptr<Hash> newSHA256() { return std::make_unique<SHA256>(); }
std::unique_ptr<Hash> newHMAC(ByteView key) { return std::make_unique<HMAC>(key); }

bool hmacEqual(ByteView a, ByteView b) {
  if (a.empty() || a.size() != b.size())
    return false;
  volatile uint8_t diff = 0;
  for (size_t i = 0; i < a.size(); i++)
    diff = diff | (a[i] ^ b[i]);
  return diff == 0;
}

error randRead(uint8_t *data, size_t size) {
  psa_crypto_init();  // cheap when it already ran
  if (psa_status_t status = psa_generate_random(data, size); status != PSA_SUCCESS)
    return errors::New("random number generator failed: " + std::to_string(status));
  return nullptr;
}

}  // namespace tesla::authentication
