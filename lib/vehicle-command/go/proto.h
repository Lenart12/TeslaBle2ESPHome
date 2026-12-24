#pragma once
// google.golang.org/protobuf: Marshal/Unmarshal on top of nanopb.

#include <cstdlib>

#include <pb_decode.h>
#include <pb_encode.h>

#include "go/go.h"

namespace tesla::proto {

/// A nanopb struct that frees its strings, bytes and lists.
template<typename T> struct Message : T {
  Message() : T{} {}
  /// Takes ownership of everything raw points to.
  explicit Message(const T &raw) : T(raw) {}
  Message(Message &&other) noexcept : T(other) { static_cast<T &>(other) = T{}; }
  Message &operator=(Message &&other) noexcept {
    if (this != &other) {
      this->Reset();
      static_cast<T &>(*this) = other;
      static_cast<T &>(other) = T{};
    }
    return *this;
  }
  Message(const Message &) = delete;
  Message &operator=(const Message &) = delete;
  ~Message() { this->Reset(); }

  void Reset() {
    pb_release(Fields(), static_cast<T *>(this));
    static_cast<T &>(*this) = T{};
  }
  static const pb_msgdesc_t *Fields() { return nanopb::MessageDescriptor<T>::fields(); }
};

std::pair<bytes, error> MarshalRaw(const pb_msgdesc_t *fields, const void *message);
error UnmarshalRaw(ByteView data, const pb_msgdesc_t *fields, void *message);

template<typename T> std::pair<bytes, error> Marshal(const T &message) {
  return MarshalRaw(nanopb::MessageDescriptor<T>::fields(), &message);
}
template<typename T> std::pair<bytes, error> Marshal(const Message<T> &message) {
  return MarshalRaw(Message<T>::Fields(), static_cast<const T *>(&message));
}
/// Replaces message. On error, message is left empty.
template<typename T> error Unmarshal(ByteView data, Message<T> *message) {
  message->Reset();
  return UnmarshalRaw(data, Message<T>::Fields(), static_cast<T *>(message));
}

/// Replaces an allocated bytes field. A nil value clears it.
void SetBytes(pb_bytes_array_t *&field, ByteView value);
/// Replaces an allocated string field. An empty string clears it, because proto3 doesn't send those.
void SetString(char *&field, const std::string &value);
/// Appends a zeroed item to an allocated repeated field.
template<typename T> T &Append(T *&items, pb_size_t &count) {
  items = static_cast<T *>(std::realloc(items, sizeof(T) * (count + 1)));
  if (items == nullptr)
    std::abort();  // same as a failed new
  items[count] = T{};
  return items[count++];
}

inline ByteView GetBytes(const pb_bytes_array_t *field) {
  return field == nullptr ? ByteView{} : ByteView{field->bytes, field->size};
}
inline bytes CopyBytes(const pb_bytes_array_t *field) {
  const ByteView view = GetBytes(field);
  return {view.begin(), view.end()};
}

}  // namespace tesla::proto
