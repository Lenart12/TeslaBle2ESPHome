#pragma once
// Port of pkg/protocol/receiver.go

#include "pkg/protocol/protobuf/messages.h"

namespace tesla::protocol {

/// Provides a channel for receiving RoutableMessages from a remote peer. The destructor is Go's Close().
/// Typically a Receiver is returned by a function that sends a request to a vehicle, and the channel only carries a
/// single response to that request.
class Receiver {
 public:
  virtual ~Receiver() = default;
  virtual go::Chan<universal::RoutableMessage> &Recv() = 0;
};

}  // namespace tesla::protocol
