#pragma once

#include <algorithm>
#include <optional>

#include "go/go.h"

namespace esphome::tesla_ble {

/// A part of the car's state that is read with one request, and when to read it.
struct PollGroup {
  static constexpr ::tesla::go::Duration FASTEST = std::chrono::seconds(1);

  ::tesla::go::Duration interval{std::chrono::seconds(90)};
  ::tesla::go::Duration charging_interval{std::chrono::seconds(20)};
  bool fast{true};  // whether it takes part in fast polling
  bool enabled{false};
  std::optional<::tesla::go::Time> last;  // nullopt means that it has to be read now

  ::tesla::go::Duration wait(bool charging, bool fast_polling) const {
    const auto normal = charging ? this->charging_interval : this->interval;
    return this->fast && fast_polling ? std::min(FASTEST, normal) : normal;
  }
  ::tesla::go::Time due(bool charging, bool fast_polling) const {
    return this->last.has_value() ? *this->last + this->wait(charging, fast_polling) : ::tesla::go::Time{};
  }
};

}  // namespace esphome::tesla_ble
