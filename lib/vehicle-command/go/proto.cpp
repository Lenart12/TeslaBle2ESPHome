#include "go/proto.h"

#ifndef PB_ENABLE_MALLOC
#error "Define PB_ENABLE_MALLOC for the whole library"
#endif

namespace tesla::proto {

std::pair<bytes, error> MarshalRaw(const pb_msgdesc_t *fields, const void *message) {
  size_t size;
  if (!pb_get_encoded_size(&size, fields, message))
    return {{}, errors::New("proto: message cannot be encoded")};
  bytes out(size);
  pb_ostream_t stream = pb_ostream_from_buffer(out.data(), out.size());
  if (!pb_encode(&stream, fields, message))
    return {{}, errors::New(std::string("proto: ") + PB_GET_ERROR(&stream))};
  return {std::move(out), nullptr};
}

error UnmarshalRaw(ByteView data, const pb_msgdesc_t *fields, void *message) {
  pb_istream_t stream = pb_istream_from_buffer(data.data(), data.size());
  if (!pb_decode(&stream, fields, message))  // releases message on failure
    return errors::New(std::string("proto: ") + PB_GET_ERROR(&stream));
  return nullptr;
}

void SetBytes(pb_bytes_array_t *&field, ByteView value) {
  pb_bytes_array_t *copy = nullptr;
  if (value.data() != nullptr) {
    copy = static_cast<pb_bytes_array_t *>(std::malloc(PB_BYTES_ARRAY_T_ALLOCSIZE(value.size())));
    if (copy == nullptr)
      std::abort();  // same as a failed new
    copy->size = value.size();
    std::memcpy(copy->bytes, value.data(), value.size());
  }
  std::free(field);  // last, because value may point into it
  field = copy;
}

void SetString(char *&field, const std::string &value) {
  std::free(field);
  field = nullptr;
  if (value.empty())
    return;  // proto3 doesn't send empty strings
  field = static_cast<char *>(std::malloc(value.size() + 1));
  if (field == nullptr)
    std::abort();
  std::memcpy(field, value.c_str(), value.size() + 1);
}

}  // namespace tesla::proto
