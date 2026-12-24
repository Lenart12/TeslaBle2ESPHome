#pragma once
// Port of internal/dispatcher/receiver.go

#include <array>

#include "internal/authentication/window.h"
#include "pkg/protocol/receiver.h"

namespace tesla::dispatcher {

constexpr size_t receiverBufferSize = 10;
constexpr size_t uuidLength = 16;
constexpr size_t addressLength = 16;

struct receiverKey {
  std::array<uint8_t, addressLength> address{};
  std::array<uint8_t, uuidLength> uuid{};
  universal::Domain domain{};

  auto operator<=>(const receiverKey &) const = default;
  std::string String() const;
};

class Dispatcher;

/// Represents a vehicle's pending response to a command.
class receiver : public protocol::Receiver {
 public:
  receiver(const receiverKey &key, Dispatcher *dispatcher, bytes id, ByteView uuid)
      : key(key), requestID(std::move(id)), uuid(uuid.begin(), uuid.end()), dispatcher_(dispatcher) {}
  /// Tells the dispatcher to stop listening for responses to this command.
  ~receiver() override;

  go::Chan<universal::RoutableMessage> &Recv() override { return this->ch; }
  /// True if the request was sent long enough ago that any included session info should be discarded as stale.
  bool expired(go::Duration lifetime) const { return go::Now() > this->requestSentAt + lifetime; }

  const receiverKey key;
  go::Chan<universal::RoutableMessage> ch{receiverBufferSize};
  const go::Time requestSentAt{go::Now()};
  authentication::SlidingWindow antireplay;
  const bytes requestID;
  const bytes uuid;  // Not in Go: of the request, also for VCSEC, whose key has none
  bool encrypted{false};  // Not in Go: whether the request asked for an encrypted reply

 protected:
  Dispatcher *dispatcher_;
};

}  // namespace tesla::dispatcher
