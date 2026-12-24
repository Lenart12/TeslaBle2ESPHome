#pragma once
// Go-like names for the generated messages, and the nil-safe getters that nanopb does not generate.

#include "car_server.pb.h"
#include "errors.pb.h"
#include "go/proto.h"
#include "keys.pb.h"
#include "signatures.pb.h"
#include "universal_message.pb.h"
#include "vcsec.pb.h"

namespace tesla {

namespace signatures {
using SessionInfo = proto::Message<Signatures_SessionInfo>;
}  // namespace signatures

namespace universal {

using RoutableMessage = proto::Message<UniversalMessage_RoutableMessage>;
using Domain = UniversalMessage_Domain;
using MessageFault_E = UniversalMessage_MessageFault_E;

inline ByteView GetProtobufMessageAsBytes(const UniversalMessage_RoutableMessage &m) {
  return m.which_payload == UniversalMessage_RoutableMessage_protobuf_message_as_bytes_tag
             ? proto::GetBytes(m.payload.protobuf_message_as_bytes)
             : ByteView{};
}
inline ByteView GetSessionInfo(const UniversalMessage_RoutableMessage &m) {
  return m.which_payload == UniversalMessage_RoutableMessage_session_info_tag ? proto::GetBytes(m.payload.session_info)
                                                                              : ByteView{};
}
inline const Signatures_SignatureData *GetSignatureData(const UniversalMessage_RoutableMessage &m) {
  return m.which_sub_sigData == UniversalMessage_RoutableMessage_signature_data_tag ? &m.sub_sigData.signature_data
                                                                                    : nullptr;
}
inline Domain GetDomain(bool present, const UniversalMessage_Destination &d) {
  return present && d.which_sub_destination == UniversalMessage_Destination_domain_tag
             ? d.sub_destination.domain
             : UniversalMessage_Domain_DOMAIN_BROADCAST;
}
inline Domain ToDomain(const UniversalMessage_RoutableMessage &m) {
  return GetDomain(m.has_to_destination, m.to_destination);
}
inline Domain FromDomain(const UniversalMessage_RoutableMessage &m) {
  return GetDomain(m.has_from_destination, m.from_destination);
}
inline MessageFault_E GetSignedMessageFault(const UniversalMessage_RoutableMessage &m) {
  return m.has_signedMessageStatus ? m.signedMessageStatus.signed_message_fault
                                   : UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_NONE;
}

/// Replaces the payload, freeing the old one.
void SetProtobufMessageAsBytes(RoutableMessage *m, ByteView value);
/// Removes the signature, or replaces it with an empty one that has the given sig_type tag.
void ClearSignatureData(RoutableMessage *m);
Signatures_SignatureData *NewSignatureData(RoutableMessage *m, pb_size_t which_sig_type);
void SetDomain(bool *present, UniversalMessage_Destination *d, Domain domain);
void SetRoutingAddress(bool *present, UniversalMessage_Destination *d, ByteView address);

}  // namespace universal

namespace carserver {
using Response = proto::Message<CarServer_Response>;
using Action = proto::Message<CarServer_Action>;
using VehicleData = CarServer_VehicleData;
}  // namespace carserver

namespace vcsec {
using FromVCSECMessage = proto::Message<VCSEC_FromVCSECMessage>;
using UnsignedMessage = proto::Message<VCSEC_UnsignedMessage>;
using ToVCSECMessage = proto::Message<VCSEC_ToVCSECMessage>;
}  // namespace vcsec

}  // namespace tesla
