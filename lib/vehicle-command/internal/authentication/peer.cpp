#include "internal/authentication/peer.h"

namespace tesla::authentication {

error Peer::extractMetadata(metadata *meta, const universal::RoutableMessage &message, const sessionInfo &info,
                            Signatures_SignatureType method) const {
  meta->AddByte(Signatures_Tag_TAG_SIGNATURE_TYPE, method);

  // Authenticate domain. Use domain from message because sender might be using BROADCAST.
  if (message.has_to_destination &&
      message.to_destination.which_sub_destination == UniversalMessage_Destination_domain_tag) {
    const int64_t domain = message.to_destination.sub_destination.domain;
    if (0 > domain || domain > 255)
      return newError(errCodeInvalidDomain, "domain out of range");
    meta->AddByte(Signatures_Tag_TAG_DOMAIN, domain);
  } else {
    return newError(errCodeInvalidDomain, "domain missing");
  }

  if (meta->Add(Signatures_Tag_TAG_PERSONALIZATION, this->verifierName) != nullptr)
    return newError(errCodeWrongPerso, "recipient name too long");

  if (go::seconds(info.expiresAt) > epochLength)
    return newError(errCodeBadParameter, "out of bounds expiration time");

  meta->Add(Signatures_Tag_TAG_EPOCH, this->epoch);
  meta->AddUint32(Signatures_Tag_TAG_EXPIRES_AT, info.expiresAt);
  meta->AddUint32(Signatures_Tag_TAG_COUNTER, info.counter);

  // For backwards compatibility, message flags are only explicitly added to the metadata hash if at least one of them
  // is set. (If a MITM clears these bits, the hashes will not match, as desired).
  if (message.flags > 0)
    meta->AddUint32(Signatures_Tag_TAG_FLAGS, message.flags);
  return nullptr;
}

bytes RequestID(const universal::RoutableMessage &message) {
  const Signatures_SignatureData *sigData = universal::GetSignatureData(message);
  if (sigData == nullptr)
    return {};
  bytes id{Signatures_SignatureType_SIGNATURE_TYPE_AES_GCM_PERSONALIZED};
  const ByteView tag = proto::GetBytes(sigData->sig_type.AES_GCM_Personalized_data.tag);
  id.insert(id.end(), tag.begin(), tag.end());
  return id;
}

std::pair<bytes, error> Peer::responseMetadata(const universal::RoutableMessage &message, ByteView id,
                                               uint32_t counter) const {
  metadata meta;
  meta.AddByte(Signatures_Tag_TAG_SIGNATURE_TYPE, Signatures_SignatureType_SIGNATURE_TYPE_AES_GCM_RESPONSE);
  meta.AddByte(Signatures_Tag_TAG_DOMAIN, universal::FromDomain(message));
  if (error err = meta.Add(Signatures_Tag_TAG_PERSONALIZATION, this->verifierName))
    return {bytes{}, err};
  meta.AddUint32(Signatures_Tag_TAG_COUNTER, counter);
  meta.AddUint32(Signatures_Tag_TAG_FLAGS, message.flags);
  meta.Add(Signatures_Tag_TAG_REQUEST_HASH, id);
  meta.AddUint32(Signatures_Tag_TAG_FAULT, universal::GetSignedMessageFault(message));
  return {meta.Checksum({}), nullptr};
}

}  // namespace tesla::authentication
