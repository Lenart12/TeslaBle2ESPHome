#include "verifier.h"

#include "internal/authentication/window.h"

namespace tesla::authentication {

std::pair<std::unique_ptr<Verifier>, error> NewVerifier(ECDHPrivateKey &privateKey, ByteView id,
                                                        universal::Domain domain, ByteView signerPublicBytes) {
  auto [session, err] = privateKey.Exchange(signerPublicBytes);
  if (err != nullptr)
    return {nullptr, err};
  if (id.size() > 255)
    return {nullptr, ErrMetadataFieldTooLong};
  auto verifier = std::make_unique<Verifier>();
  verifier->domain = domain;
  verifier->verifierName.assign(id.begin(), id.end());
  verifier->session = std::move(session);
  verifier->rotateEpochIfNeeded(false);
  return {std::move(verifier), nullptr};
}

error Verifier::signatureError(universal::MessageFault_E code, ByteView challenge) {
  SignedInfo info = this->SignedSessionInfo(challenge);
  if (info.err != nullptr)
    return newError(errCodeInternal, "Error collecting session info after encountering " + errCodeString(code));
  auto err = std::make_shared<InvalidSignatureError>();
  err->Code = code;
  err->EncodedInfo = std::move(info.encodedInfo);
  err->Tag = std::move(info.tag);
  return err;
}

void Verifier::rotateEpochIfNeeded(bool force) {
  if (force || this->timeZero == go::Time{} || this->counter == 0xFFFFFFFF ||
      this->timestamp() > uint32_t(epochLength / go::seconds(1))) {
    randRead(this->epoch.data(), this->epoch.size());
    this->timeZero = go::Now();
    this->counter = 0;
  }
}

signatures::SessionInfo Verifier::SessionInfo() {
  this->rotateEpochIfNeeded(false);
  signatures::SessionInfo info;
  info.counter = this->counter;
  proto::SetBytes(info.publicKey, this->session->LocalPublicBytes());
  proto::SetBytes(info.epoch, this->epoch);
  info.clock_time = this->timestamp();
  info.handle = this->handle;
  return info;
}

SignedInfo Verifier::SignedSessionInfo(ByteView challenge) {
  auto [encodedInfo, err] = proto::Marshal(this->SessionInfo());
  if (err != nullptr)
    return {{}, {}, err};
  auto [tag, tagErr] = this->session->SessionInfoHMAC(this->verifierName, challenge, encodedInfo);
  return {std::move(encodedInfo), std::move(tag), tagErr};
}

error Verifier::SetSessionInfo(ByteView challenge, universal::RoutableMessage *message) {
  SignedInfo info = this->SignedSessionInfo(challenge);
  if (info.err != nullptr)
    return info.err;
  universal::SetProtobufMessageAsBytes(message, info.encodedInfo);
  message->which_payload = UniversalMessage_RoutableMessage_session_info_tag;  // same type, same place in the union
  Signatures_SignatureData *data = universal::NewSignatureData(message, Signatures_SignatureData_session_info_tag_tag);
  proto::SetBytes(data->sig_type.session_info_tag.tag, info.tag);
  return nullptr;
}

std::pair<bytes, error> Verifier::Verify(const universal::RoutableMessage &message) {
  this->rotateEpochIfNeeded(false);
  const Signatures_SignatureData *sigData = universal::GetSignatureData(message);
  if (sigData == nullptr)
    return {bytes{}, newError(errCodeBadParameter, "signature data missing")};
  const ByteView uuid = proto::GetBytes(message.uuid);
  uint32_t counter;
  bytes plaintext;

  switch (sigData->which_sig_type) {
    case Signatures_SignatureData_AES_GCM_Personalized_data_tag: {
      const auto &gcm = sigData->sig_type.AES_GCM_Personalized_data;
      const sessionInfo info{counter = gcm.counter, gcm.expires_at};
      if (error err = this->verifySessionInfo_(message, info, proto::GetBytes(gcm.epoch)))
        return {bytes{}, err};
      metadata meta;
      if (error err = this->extractMetadata(&meta, message, info,
                                            Signatures_SignatureType_SIGNATURE_TYPE_AES_GCM_PERSONALIZED))
        return {bytes{}, err};
      auto [decrypted, err] = this->decrypt_(message, proto::GetBytes(gcm.nonce), proto::GetBytes(gcm.tag), &meta);
      if (err != nullptr)
        return {bytes{}, err};
      plaintext = std::move(decrypted);
      break;
    }
    default:
      return {bytes{}, newError(errCodeBadParameter, "unrecognized authentication method")};
  }

  if (counter > 0) {
    const WindowUpdate update = updateSlidingWindow(this->counter, this->window, counter);
    this->counter = update.counter;
    this->window = update.window;
    if (!update.ok)
      return {bytes{}, this->signatureError(errCodeInvalidToken, uuid)};
  }
  return {std::move(plaintext), nullptr};
}

std::pair<bytes, error> Verifier::decrypt_(const universal::RoutableMessage &message, ByteView nonce, ByteView tag,
                                           metadata *meta) {
  const ByteView uuid = proto::GetBytes(message.uuid);
  if (nonce.size() != nonceLength)
    return {bytes{},
            this->signatureError(UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_IV_INCORRECT_LENGTH, uuid)};
  auto [plaintext, err] =
      this->session->Decrypt(nonce, universal::GetProtobufMessageAsBytes(message), meta->Checksum({}), tag);
  if (err != nullptr)
    return {bytes{}, this->signatureError(errCodeInvalidSignature, uuid)};
  return {std::move(plaintext), nullptr};
}

error Verifier::verifySessionInfo_(const universal::RoutableMessage &message, const sessionInfo &info,
                                   ByteView epoch) {
  const ByteView uuid = proto::GetBytes(message.uuid);
  if (universal::ToDomain(message) != this->domain && this->domain != UniversalMessage_Domain_DOMAIN_BROADCAST)
    return newError(errCodeInvalidDomain, "wrong domain");
  if (epoch.data() != nullptr && !Equal(epoch, this->epoch))
    return this->signatureError(errCodeInvalidEpoch, uuid);
  if (info.expiresAt != 0 && info.expiresAt < this->timestamp())
    return this->signatureError(errCodeExpired, uuid);
  if (go::seconds(info.expiresAt) > epochLength)
    return this->signatureError(errCodeBadParameter, uuid);
  if (info.counter == 0 || info.counter < this->counter) {
    // A message that arrives out of order must have a short expiration time remaining.
    if (info.expiresAt == 0 || info.expiresAt - this->timestamp() > maxSecondsWithoutCounter)
      return this->signatureError(UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_TIME_TO_LIVE_TOO_LONG, uuid);
  }
  return nullptr;
}

error Verifier::Encrypt(universal::RoutableMessage *message, ByteView id, uint32_t counter) {
  auto [authenticatedData, metaErr] = this->responseMetadata(*message, id, counter);
  if (metaErr != nullptr)
    return metaErr;
  auto [sealed, err] = this->session->Encrypt(universal::GetProtobufMessageAsBytes(*message), authenticatedData);
  if (err != nullptr)
    return err;
  universal::SetProtobufMessageAsBytes(message, sealed.ciphertext);
  auto &gcm = universal::NewSignatureData(message, Signatures_SignatureData_AES_GCM_Response_data_tag)
                  ->sig_type.AES_GCM_Response_data;
  gcm.counter = counter;
  proto::SetBytes(gcm.nonce, sealed.nonce);
  proto::SetBytes(gcm.tag, sealed.tag);
  return nullptr;
}

}  // namespace tesla::authentication
