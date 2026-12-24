#include "internal/authentication/window.h"

#include "internal/authentication/crypto.h"

namespace tesla::authentication {

WindowUpdate updateSlidingWindow(uint32_t counter, uint64_t window, uint32_t newCounter) {
  if (counter == newCounter)
    return {counter, window, false};  // This counter value has been used before.

  if (newCounter < counter) {
    // This message arrived out of order.
    const uint32_t age = counter - newCounter;
    if (age > windowSize) {
      // Our history doesn't go back this far, so we can't determine if we've seen this newCounter value before.
      return {counter, window, false};
    }
    if ((window >> (age - 1) & 1) == 1)
      return {counter, window, false};  // The newCounter value has been used before.
    return {counter, window | uint64_t(1) << (age - 1), true};
  }

  // If we've reached this point, newCounter > counter, so newCounter is valid.
  // Compute how far we need to shift our sliding window. Unlike Go, C++ leaves shifts of 64 or more undefined.
  const uint32_t shiftCount = newCounter - counter;
  window = shiftCount < 64 ? window << shiftCount : 0;
  // We need to set the bit in our window that corresponds to counter (if newCounter = counter + 1, then this is the
  // first [LSB] of the window).
  if (shiftCount <= 64)
    window |= uint64_t(1) << (shiftCount - 1);
  return {newCounter, window, true};
}

bool SlidingWindow::Update(uint32_t counter) {
  if (!this->used_) {
    this->used_ = true;
    this->counter_ = counter;
    return true;
  }
  const WindowUpdate update = updateSlidingWindow(this->counter_, this->history_, counter);
  this->counter_ = update.counter;
  this->history_ = update.window;
  return update.ok;
}

}  // namespace tesla::authentication
