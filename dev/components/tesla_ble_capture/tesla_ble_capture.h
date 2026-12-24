#pragma once

#include <deque>
#include <mutex>
#include <vector>

#include "esphome/core/component.h"

namespace esphome::tesla_ble_capture {

class Capture : public Component {
 public:
  void setup() override;
  void loop() override;
  /// Called by the worker thread, before it decodes a reply.
  void add(char kind, const uint8_t *data, size_t size);

 protected:
  struct Reply {
    char kind;
    unsigned stack_left;
    std::vector<uint8_t> data;
  };
  std::mutex mutex_;
  std::deque<Reply> replies_;
  size_t queued_{0};  // bytes
  unsigned lost_{0};
  unsigned number_{0};
  size_t sent_{0};  // of the first reply
};

}  // namespace esphome::tesla_ble_capture
