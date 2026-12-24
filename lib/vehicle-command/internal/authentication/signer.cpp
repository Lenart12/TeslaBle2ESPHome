#include "internal/authentication/signer.h"

#include <algorithm>

namespace tesla::authentication {

SignerResult NewSigner(ECDHPrivateKey &privateKey, ByteView verifierName, const signatures::SessionInfo &verifierInfo) {
  if (verifierName.size() > 255)
    return {nullptr, ErrMetadataFieldTooLong};
  auto [session, err] = privateKey.Exchange(proto::GetBytes(verifierInfo.publicKey));
  if (err != nullptr)
    return {nullptr, err};
  auto signer = std::make_unique<Signer>();
  signer->verifierName.assign(verifierName.begin(), verifierName.end());
  signer->session = std::move(session);
  signer->counter = verifierInfo.counter;
  signer->timeZero = epochStartTime(verifierInfo.clock_time);
  signer->setTime = verifierInfo.clock_time;
  signer->verifierPublicBytes = proto::CopyBytes(verifierInfo.publicKey);
  const ByteView epoch = proto::GetBytes(verifierInfo.epoch);
  std::copy_n(epoch.begin(), std::min(epoch.size(), signer->epoch.size()), signer->epoch.begin());
  return {std::move(signer), nullptr};
}

SignerResult NewAuthenticatedSigner(ECDHPrivateKey &privateKey, ByteView verifierName, ByteView challenge,
                                    ByteView encodedInfo, ByteView tag) {
  signatures::SessionInfo info;
  if (proto::Unmarshal(encodedInfo, &info) != nullptr)
    return {nullptr, newError(errCodeDecoding, "invalid session info protobuf")};
  auto [signer, err] = NewSigner(privateKey, verifierName, info);
  if (err != nullptr)
    return {nullptr, err};
  auto [validTag, tagErr] = signer->session->SessionInfoHMAC(verifierName, challenge, encodedInfo);
  if (tagErr != nullptr)
    return {nullptr, tagErr};
  if (!hmacEqual(validTag, tag))
    return {nullptr, newError(errCodeInvalidSignature, "session info hmac invalid")};
  return {std::move(signer), nullptr};
}

error Signer::UpdateSessionInfo(const signatures::SessionInfo &info) {
  if (!Equal(proto::GetBytes(info.publicKey), this->verifierPublicBytes))
    return newError(errCodeUnknownKey, "public key in SessionInfo doesn't match value used to initialize Signer");
  const ByteView epoch = proto::GetBytes(info.epoch);
  if (!Equal(this->epoch, epoch) || this->setTime <= info.clock_time) {
    if (this->counter < info.counter)
      this->counter = info.counter;
    std::copy_n(epoch.begin(), std::min(epoch.size(), this->epoch.size()), this->epoch.begin());
    this->setTime = info.clock_time;
    this->timeZero = epochStartTime(info.clock_time);
  }
  return nullptr;
}

error Signer::UpdateSignedSessionInfo(ByteView challenge, ByteView encodedInfo, ByteView tag) {
  auto [validTag, err] = this->session->SessionInfoHMAC(this->verifierName, challenge, encodedInfo);
  if (err != nullptr)
    return err;
  if (!hmacEqual(validTag, tag))
    return newError(errCodeInvalidSignature, "session info hmac invalid");
  signatures::SessionInfo info;
  if (proto::Unmarshal(encodedInfo, &info) != nullptr)
    return newError(errCodeDecoding, "invalid session info protobuf");
  return this->UpdateSessionInfo(info);
}

void Signer::setIdentity_(Signatures_SignatureData *data) const {
  data->has_signer_identity = true;
  data->signer_identity.which_identity_type = Signatures_KeyIdentity_public_key_tag;
  data->signer_identity.identity_type.public_key = nullptr;
  proto::SetBytes(data->signer_identity.identity_type.public_key, this->session->LocalPublicBytes());
}

error Signer::encryptWithCounter(universal::RoutableMessage *message, go::Duration expiresIn, uint32_t counter) {
  Signatures_SignatureData *data =
      universal::NewSignatureData(message, Signatures_SignatureData_AES_GCM_Personalized_data_tag);
  this->setIdentity_(data);
  auto &gcmData = data->sig_type.AES_GCM_Personalized_data;
  proto::SetBytes(gcmData.epoch, this->epoch);
  gcmData.counter = counter;
  gcmData.expires_at = this->expiresAt_(expiresIn);

  metadata meta;
  if (error err = this->extractMetadata(&meta, *message, {gcmData.counter, gcmData.expires_at},
                                        Signatures_SignatureType_SIGNATURE_TYPE_AES_GCM_PERSONALIZED))
    return err;
  if (message->which_payload != UniversalMessage_RoutableMessage_protobuf_message_as_bytes_tag)
    return newError(errCodeBadParameter, "Missing protobuf message");
  auto [sealed, err] =
      this->session->Encrypt(universal::GetProtobufMessageAsBytes(*message), meta.Checksum({}));
  if (err != nullptr)
    return err;  // Unlike Go, the plaintext is still in message here. Callers do not send it after an error.
  proto::SetBytes(gcmData.nonce, sealed.nonce);
  proto::SetBytes(gcmData.tag, sealed.tag);
  universal::SetProtobufMessageAsBytes(message, sealed.ciphertext);
  return nullptr;
}

error Signer::Encrypt(universal::RoutableMessage *message, go::Duration expiresIn) {
  if (this->counter == 0xFFFFFFFF)
    return newError(errCodeInvalidToken, "counter rollover");
  this->counter++;
  return this->encryptWithCounter(message, expiresIn, this->counter);
}

std::pair<uint32_t, error> Signer::Decrypt(universal::RoutableMessage *message, ByteView id) {
  const Signatures_SignatureData *data = universal::GetSignatureData(*message);
  if (data == nullptr || data->which_sig_type != Signatures_SignatureData_AES_GCM_Response_data_tag)
    return {0, newError(errCodeBadParameter, "missing AES-GCM data")};
  const auto &gcmInfo = data->sig_type.AES_GCM_Response_data;
  if (proto::GetBytes(gcmInfo.nonce).size() != nonceLength)
    return {0, newError(UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_IV_INCORRECT_LENGTH,
                        "invalid AES-GCM nonce length")};
  const uint32_t counter = gcmInfo.counter;
  auto [authenticatedData, metaErr] = this->responseMetadata(*message, id, counter);
  if (metaErr != nullptr)
    return {0, metaErr};
  auto [plaintext, err] =
      this->session->Decrypt(proto::GetBytes(gcmInfo.nonce), universal::GetProtobufMessageAsBytes(*message),
                             authenticatedData, proto::GetBytes(gcmInfo.tag));
  if (err != nullptr)
    return {0, err};
  // An empty plaintext is valid, and must stay distinguishable from a missing one
  static constexpr uint8_t EMPTY = 0;
  universal::SetProtobufMessageAsBytes(message, plaintext.empty() ? ByteView{&EMPTY, 0} : ByteView{plaintext});
  universal::ClearSignatureData(message);
  return {counter, nullptr};
}

}  // namespace tesla::authentication
