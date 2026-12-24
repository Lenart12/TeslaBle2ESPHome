#include "pkg/protocol/protobuf/messages.h"

namespace tesla::universal {

void SetProtobufMessageAsBytes(RoutableMessage *m, ByteView value) {
  pb_bytes_array_t *copy = nullptr;
  proto::SetBytes(copy, value);
  RoutableMessage old;  // frees whatever the payload was
  old.which_payload = m->which_payload;
  old.payload = m->payload;
  m->which_payload = UniversalMessage_RoutableMessage_protobuf_message_as_bytes_tag;
  m->payload = {};
  m->payload.protobuf_message_as_bytes = copy;
}

void ClearSignatureData(RoutableMessage *m) {
  RoutableMessage old;
  old.which_sub_sigData = m->which_sub_sigData;
  old.sub_sigData = m->sub_sigData;
  m->which_sub_sigData = 0;
  m->sub_sigData = {};
}

Signatures_SignatureData *NewSignatureData(RoutableMessage *m, pb_size_t which_sig_type) {
  ClearSignatureData(m);
  m->which_sub_sigData = UniversalMessage_RoutableMessage_signature_data_tag;
  m->sub_sigData.signature_data.which_sig_type = which_sig_type;
  return &m->sub_sigData.signature_data;
}

void SetDomain(bool *present, UniversalMessage_Destination *d, Domain domain) {
  if (*present && d->which_sub_destination == UniversalMessage_Destination_routing_address_tag)
    std::free(d->sub_destination.routing_address);
  *present = true;
  d->which_sub_destination = UniversalMessage_Destination_domain_tag;
  d->sub_destination = {};
  d->sub_destination.domain = domain;
}

void SetRoutingAddress(bool *present, UniversalMessage_Destination *d, ByteView address) {
  pb_bytes_array_t *copy = nullptr;
  proto::SetBytes(copy, address);
  if (*present && d->which_sub_destination == UniversalMessage_Destination_routing_address_tag)
    std::free(d->sub_destination.routing_address);
  *present = true;
  d->which_sub_destination = UniversalMessage_Destination_routing_address_tag;
  d->sub_destination.routing_address = copy;
}

}  // namespace tesla::universal
