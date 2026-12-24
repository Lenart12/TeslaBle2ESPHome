#pragma once
// Port of internal/authentication/error.go

#include "pkg/protocol/protobuf/messages.h"

namespace tesla::authentication {

constexpr auto errCodeBusy = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_BUSY;
constexpr auto errCodeUnknownKey = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID;
constexpr auto errCodeInvalidSignature = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INVALID_SIGNATURE;
constexpr auto errCodeInvalidToken = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INVALID_TOKEN_OR_COUNTER;
constexpr auto errCodeInvalidDomain = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INVALID_DOMAINS;
constexpr auto errCodeDecoding = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_DECODING;
constexpr auto errCodeInternal = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INTERNAL;
constexpr auto errCodeWrongPerso = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_WRONG_PERSONALIZATION;
constexpr auto errCodeBadParameter = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_BAD_PARAMETER;
constexpr auto errCodeInvalidEpoch = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INCORRECT_EPOCH;

/// Returns a CamelCase error string for code.
std::string errCodeString(universal::MessageFault_E code);

/// Represents a protocol-layer error. (Go: authentication.Error)
class ProtocolError : public Error {
 public:
  ProtocolError(universal::MessageFault_E code, std::string info) : Code(code), Info(std::move(info)) {}
  std::string String() const override;
  static const void *TypeID();
  const void *As(const void *id) const override { return id == TypeID() ? this : nullptr; }

  universal::MessageFault_E Code;
  std::string Info;
};

error newError(universal::MessageFault_E code, std::string info);

}  // namespace tesla::authentication
