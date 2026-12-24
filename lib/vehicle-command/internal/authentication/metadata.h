#pragma once
// Port of internal/authentication/metadata.go
// Metadata can include shared state as well as metadata sent explicitly over the wire. In order to authenticate
// metadata cryptographically, it must be encoded into bytes. The conversion must be injective: no two sets of metadata
// can result in the same bytes.

#include "internal/authentication/crypto.h"

namespace tesla::authentication {

/// Indicates a programming error (as opposed to a run-time error).
extern const error errOutOfOrderMetadata;
/// Indicates an authenticated field (such as a verifier name) is too long for the serialization format.
extern const error ErrMetadataFieldTooLong;

class metadata {
 public:
  metadata() : metadata(newSHA256()) {}
  explicit metadata(std::unique_ptr<Hash> context) : Context(std::move(context)) {}

  /// Add a (tag, value) pair to the list of metadata values. A nil value is skipped.
  error Add(Signatures_Tag tag, ByteView value);
  error AddByte(Signatures_Tag tag, uint8_t value) { return this->Add(tag, {&value, 1}); }
  error AddUint32(Signatures_Tag tag, uint32_t value);
  bytes Checksum(ByteView message);

  std::unique_ptr<Hash> Context;

 protected:
  Signatures_Tag last_{Signatures_Tag_TAG_SIGNATURE_TYPE};
};

}  // namespace tesla::authentication
