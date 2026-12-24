#include "internal/authentication/metadata.h"

namespace tesla::authentication {

const error errOutOfOrderMetadata = errors::New("metadata items need to be added in increasing tag order");
const error ErrMetadataFieldTooLong = errors::New("metadata fields can't be more than 255 bytes long");

error metadata::Add(Signatures_Tag tag, ByteView value) {
  if (tag < this->last_)
    return errOutOfOrderMetadata;
  if (value.data() == nullptr)
    return nullptr;
  if (value.size() > 255)
    return ErrMetadataFieldTooLong;
  this->last_ = tag;
  const uint8_t header[] = {uint8_t(tag), uint8_t(value.size())};
  this->Context->Write(header);
  this->Context->Write(value);
  return nullptr;
}

error metadata::AddUint32(Signatures_Tag tag, uint32_t value) {
  const uint8_t buffer[] = {uint8_t(value >> 24), uint8_t(value >> 16), uint8_t(value >> 8), uint8_t(value)};
  return this->Add(tag, buffer);
}

bytes metadata::Checksum(ByteView message) {
  const uint8_t end[] = {uint8_t(Signatures_Tag_TAG_END)};
  this->Context->Write(end);
  this->Context->Write(message);
  return this->Context->Sum();
}

}  // namespace tesla::authentication
