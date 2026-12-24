#include "internal/authentication/error.h"

namespace tesla::authentication {

std::string errCodeString(universal::MessageFault_E code) {
  // "MESSAGEFAULT_ERROR_INCORRECT_EPOCH" -> "IncorrectEpoch"
  constexpr size_t PREFIX = sizeof("MESSAGEFAULT_ERROR_") - 1;
  const std::string all_caps = UniversalMessage_MessageFault_E_name(code);
  if (all_caps.size() <= PREFIX)
    return all_caps;
  std::string camel_case;
  bool lower_case_next = false;
  for (size_t i = PREFIX; i < all_caps.size(); i++) {
    const char c = all_caps[i];
    if (c == '_') {
      lower_case_next = false;
    } else {
      camel_case.push_back(lower_case_next && c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c);
      lower_case_next = true;
    }
  }
  return camel_case;
}

const void *ProtocolError::TypeID() {
  static const char id = 0;
  return &id;
}

std::string ProtocolError::String() const {
  return this->Info.empty() ? errCodeString(this->Code) : errCodeString(this->Code) + ": " + this->Info;
}

error newError(universal::MessageFault_E code, std::string info) {
  return std::make_shared<ProtocolError>(code, std::move(info));
}

}  // namespace tesla::authentication
