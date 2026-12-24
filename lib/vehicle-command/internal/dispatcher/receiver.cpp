#include "internal/dispatcher/receiver.h"

#include "internal/dispatcher/dispatcher.h"

namespace tesla::dispatcher {

std::string receiverKey::String() const {
  return "<" + Hex(this->address) + "-" + Hex(this->uuid) + ": " + UniversalMessage_Domain_name(this->domain) + ">";
}

receiver::~receiver() { this->dispatcher_->closeHandler(this); }

}  // namespace tesla::dispatcher
