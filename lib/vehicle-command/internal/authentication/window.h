#pragma once
// Port of internal/authentication/window.go

#include <cstdint>

namespace tesla::authentication {

struct WindowUpdate {
  uint32_t counter;
  uint64_t window;
  bool ok;
};

/// Takes the current counter value (i.e., the highest counter value of any authentic message received so far), the
/// current sliding window, and the newCounter value from an incoming message. ok is true if it could confirm that
/// newCounter has never been previously used. If ok is false, counter and window are returned unchanged.
WindowUpdate updateSlidingWindow(uint32_t counter, uint64_t window, uint32_t newCounter);

class SlidingWindow {
 public:
  bool Update(uint32_t counter);

 protected:
  uint64_t history_{0};
  uint32_t counter_{0};
  bool used_{false};
};

}  // namespace tesla::authentication
