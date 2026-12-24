#include "internal/authentication/native.h"

#include <psa/crypto.h>

#include "internal/authentication/metadata.h"

namespace tesla::authentication {

namespace {
error psaError(const char *what, psa_status_t status) {
  return errors::New(std::string(what) + " failed: PSA error " + std::to_string(status));
}

psa_key_attributes_t ecdhAttributes() {
  psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
  psa_set_key_type(&attr, PSA_KEY_TYPE_ECC_KEY_PAIR(PSA_ECC_FAMILY_SECP_R1));
  psa_set_key_bits(&attr, 256);
  psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_DERIVE | PSA_KEY_USAGE_EXPORT);
  psa_set_key_algorithm(&attr, PSA_ALG_ECDH);
  return attr;
}
}  // namespace

NativeSession::~NativeSession() { psa_destroy_key(this->gcm); }

std::pair<Sealed, error> NativeSession::Encrypt(ByteView plaintext, ByteView associatedData) {
  Sealed out;
  out.nonce.resize(nonceLength);
  if (error err = randRead(out.nonce.data(), out.nonce.size()); err != nullptr)
    return {Sealed{}, err};
  const size_t length = plaintext.size();
  out.ciphertext.resize(length + tagLength);
  size_t written;
  // The ESP32's driver rejects a null pointer even when the length is 0
  const uint8_t *input = length != 0 ? plaintext.data() : out.nonce.data();
  if (psa_status_t status = psa_aead_encrypt(this->gcm, PSA_ALG_GCM, out.nonce.data(), out.nonce.size(),
                                             associatedData.data(), associatedData.size(), input, length,
                                             out.ciphertext.data(), out.ciphertext.size(), &written);
      status != PSA_SUCCESS)
    return {Sealed{}, psaError("AES-GCM encryption", status)};
  out.tag.assign(out.ciphertext.begin() + length, out.ciphertext.end());
  out.ciphertext.resize(length);
  return {std::move(out), nullptr};
}

std::pair<bytes, error> NativeSession::Decrypt(ByteView nonce, ByteView ciphertext, ByteView associatedData,
                                               ByteView tag) {
  if (tag.size() != tagLength)
    return {bytes{}, errors::New("AES-GCM tag has the wrong length")};
  bytes ctAndTag;
  ctAndTag.reserve(ciphertext.size() + tag.size());
  ctAndTag.insert(ctAndTag.end(), ciphertext.begin(), ciphertext.end());
  ctAndTag.insert(ctAndTag.end(), tag.begin(), tag.end());
  // One spare byte, so that an empty plaintext still has an address
  bytes plaintext(ciphertext.size() + 1);
  size_t written;
  if (psa_status_t status = psa_aead_decrypt(this->gcm, PSA_ALG_GCM, nonce.data(), nonce.size(), associatedData.data(),
                                             associatedData.size(), ctAndTag.data(), ctAndTag.size(), plaintext.data(),
                                             plaintext.size(), &written);
      status != PSA_SUCCESS)
    return {bytes{}, psaError("AES-GCM decryption", status)};
  plaintext.resize(written);
  return {std::move(plaintext), nullptr};
}

bytes NativeSession::subkey(ByteView label) {
  auto kdf = newHMAC(this->key);
  kdf->Write(label);
  return kdf->Sum();
}

std::unique_ptr<Hash> NativeSession::NewHMAC(const std::string &label) {
  return newHMAC(this->subkey(AsBytes(label)));
}

std::pair<bytes, error> NativeSession::SessionInfoHMAC(ByteView id, ByteView challenge, ByteView encodedInfo) {
  metadata meta(this->NewHMAC(labelSessionInfo));
  if (error err = meta.AddByte(Signatures_Tag_TAG_SIGNATURE_TYPE, Signatures_SignatureType_SIGNATURE_TYPE_HMAC))
    return {bytes{}, err};
  if (error err = meta.Add(Signatures_Tag_TAG_PERSONALIZATION, id))
    return {bytes{}, err};
  if (error err = meta.Add(Signatures_Tag_TAG_CHALLENGE, challenge))
    return {bytes{}, err};
  return {meta.Checksum(encodedInfo), nullptr};
}

NativeECDHKey::~NativeECDHKey() { psa_destroy_key(this->key_); }

std::pair<bytes, error> NativeECDHKey::sharedSecret(ByteView publicBytes) {
  // Only uncompressed points are supported, like elliptic.Unmarshal
  if (publicBytes.size() != this->public_.size() || publicBytes[0] != 0x04)
    return {bytes{}, ErrInvalidPublicKey};
  bytes sharedSecret(32);
  size_t length;
  const psa_status_t status = psa_raw_key_agreement(PSA_ALG_ECDH, this->key_, publicBytes.data(), publicBytes.size(),
                                                    sharedSecret.data(), sharedSecret.size(), &length);
  if (status == PSA_ERROR_INVALID_ARGUMENT)
    return {bytes{}, ErrInvalidPublicKey};
  if (status != PSA_SUCCESS)
    return {bytes{}, psaError("key agreement", status)};
  return {std::move(sharedSecret), nullptr};
}

std::pair<std::shared_ptr<Session>, error> NativeECDHKey::Exchange(ByteView publicBytes) {
  auto [sharedSecret, err] = this->sharedSecret(publicBytes);
  if (err != nullptr)
    return {nullptr, err};
  // SHA1 is used to maintain compatibility with existing vehicle code, and is safe to use in this context since we're
  // just mapping a pseudo-random curve point into a pseudo-random bit string. Collision resistance isn't needed.
  bytes digest(PSA_HASH_LENGTH(PSA_ALG_SHA_1));
  size_t length;
  psa_status_t status = psa_hash_compute(PSA_ALG_SHA_1, sharedSecret.data(), sharedSecret.size(), digest.data(),
                                         digest.size(), &length);
  if (status != PSA_SUCCESS)
    return {nullptr, psaError("SHA-1", status)};
  auto session = std::make_shared<NativeSession>();
  session->key.assign(digest.begin(), digest.begin() + SharedKeySizeBytes);

  psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
  psa_set_key_type(&attr, PSA_KEY_TYPE_AES);
  psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_ENCRYPT | PSA_KEY_USAGE_DECRYPT);
  psa_set_key_algorithm(&attr, PSA_ALG_GCM);
  status = psa_import_key(&attr, session->key.data(), session->key.size(), &session->gcm);
  if (status != PSA_SUCCESS)
    return {nullptr, psaError("AES key import", status)};
  session->localPublic.assign(this->public_.begin(), this->public_.end());
  return {std::move(session), nullptr};
}

error NativeECDHKey::loadPublic() {
  size_t length;
  if (psa_status_t status = psa_export_public_key(this->key_, this->public_.data(), this->public_.size(), &length);
      status != PSA_SUCCESS)
    return psaError("public key export", status);
  return nullptr;
}

bytes NativeECDHKey::PrivateBytes() const {
  bytes scalar(32);
  size_t length;
  if (psa_export_key(this->key_, scalar.data(), scalar.size(), &length) != PSA_SUCCESS)
    return {};
  return scalar;
}

std::pair<std::shared_ptr<NativeECDHKey>, error> NewECDHPrivateKey() {
  psa_crypto_init();  // a failure shows up in the next call
  auto native = std::make_shared<NativeECDHKey>();
  const psa_key_attributes_t attr = ecdhAttributes();
  if (psa_status_t status = psa_generate_key(&attr, &native->key_); status != PSA_SUCCESS)
    return {nullptr, psaError("key generation", status)};
  if (error err = native->loadPublic())
    return {nullptr, err};
  return {std::move(native), nullptr};
}

std::shared_ptr<NativeECDHKey> UnmarshalECDHPrivateKey(ByteView privateScalar) {
  if (privateScalar.size() != 32)
    return nullptr;
  psa_crypto_init();
  auto native = std::make_shared<NativeECDHKey>();
  const psa_key_attributes_t attr = ecdhAttributes();
  if (psa_import_key(&attr, privateScalar.data(), privateScalar.size(), &native->key_) != PSA_SUCCESS ||
      native->loadPublic() != nullptr)
    return nullptr;
  return native;
}

}  // namespace tesla::authentication
