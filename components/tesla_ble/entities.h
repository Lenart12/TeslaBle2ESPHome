#pragma once
// Turns the car's state into entity states. The calls are generated from entities.yaml.

#ifdef USE_ESP32

#include <algorithm>
#include <cmath>
#include <optional>

#include "tesla_ble.h"

#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif
#ifdef USE_CLIMATE
#include "esphome/components/climate/climate.h"
#endif
#ifdef USE_COVER
#include "esphome/components/cover/cover.h"
#endif
#ifdef USE_LOCK
#include "esphome/components/lock/lock.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_SELECT
#include "esphome/components/select/select.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif

/// An optional field of a CarServer state: nullopt if the car didn't send it.
#define TESLA_BLE_FIELD(state, field) \
  ((state).which_optional_##field != 0 ? std::optional((state).optional_##field.field) : std::nullopt)
/// Which variant a CarServer "enum message" holds, as a tag.
#define TESLA_BLE_TYPE(state, field) \
  ((state).has_##field && (state).field.which_type != 0 ? std::optional<int>((state).field.which_type) : std::nullopt)

namespace esphome::tesla_ble {

// ---- Conversions used in entities.yaml ----

/// Reports "ajar" and "failed to unlatch" as open.
inline std::optional<bool> is_open(VCSEC_ClosureState_E state) {
  if (state == VCSEC_ClosureState_E_CLOSURESTATE_UNKNOWN)
    return std::nullopt;
  return state != VCSEC_ClosureState_E_CLOSURESTATE_CLOSED;
}
std::optional<VCSEC_ClosureState_E> windows_state(const CarServer_ClosuresState &state);
/// The tires with a warning, for example "Front left, Rear right (serious)", or "None".
std::optional<std::string> tire_warning(const CarServer_TirePressureState &state);
/// ISO 8601, which Home Assistant expects for a timestamp.
std::string timestamp_to_string(int64_t seconds);
/// The schedules that are switched on, for example "Home: Mon Tue 23:00-06:00".
std::string schedules_to_string(const CarServer_ChargeScheduleState &state);
std::string schedules_to_string(const CarServer_PreconditioningScheduleState &state);

/// The front seats have Auto after their levels. While it is on, the level that the car picked isn't shown.
constexpr size_t SEAT_HEATER_AUTO = 4;
inline std::optional<size_t> seat_heater(std::optional<bool> automatic, std::optional<int32_t> level) {
  return automatic.value_or(false) ? SEAT_HEATER_AUTO : std::optional<size_t>(level);
}
template<::tesla::vehicle::SeatPosition SEAT>
error set_seat_heater(Vehicle &vehicle, const Context &ctx, size_t option) {
  if (option == SEAT_HEATER_AUTO)
    return vehicle.AutoSeatAndClimate(ctx, {SEAT}, true);
  return vehicle.SetSeatHeater(ctx, {{SEAT, ::tesla::vehicle::Level(option)}});  // the car turns Auto off by itself
}

/// Tesla's command moves the trunk either way, so this leaves an open one alone.
error open_trunk(Vehicle &vehicle, const Context &ctx);

// ---- Entities ----

#ifdef USE_BUTTON
class TeslaButton : public button::Button, public Parented<TeslaBLE> {
 public:
  TeslaButton(TeslaBLE *parent, Command command) : Parented(parent), command_(command) {}

 protected:
  void press_action() override { this->parent_->send(this->command_); }
  Command command_;
};

/// Calls a method of the hub.
class TeslaHubButton : public button::Button, public Parented<TeslaBLE> {
 public:
  TeslaHubButton(TeslaBLE *parent, void (TeslaBLE::*method)()) : Parented(parent), method_(method) {}

 protected:
  void press_action() override { (this->parent_->*this->method_)(); }
  void (TeslaBLE::*method_)();
};
#endif

// The entities below don't publish what they were told to do. Polling starts right after a command, so they show what the
// car really did.

#ifdef USE_SWITCH
class TeslaSwitch : public switch_::Switch, public Parented<TeslaBLE> {
 public:
  TeslaSwitch(TeslaBLE *parent, Command on, Command off) : Parented(parent), on_(on), off_(off) {}

 protected:
  void write_state(bool state) override { this->parent_->send(state ? this->on_ : this->off_); }
  Command on_, off_;
};

/// Calls a method of the hub and publishes the new state immediately.
class TeslaHubSwitch : public switch_::Switch, public Component, public Parented<TeslaBLE> {
 public:
  TeslaHubSwitch(TeslaBLE *parent, void (TeslaBLE::*method)(bool)) : Parented(parent), method_(method) {}
  void setup() override { this->restore(); }

 protected:
  void write_state(bool state) override {
    (this->parent_->*this->method_)(state);
    this->publish_state(state);
  }
  void (TeslaBLE::*method_)(bool);
};
#endif

#ifdef USE_NUMBER
class TeslaNumber : public number::Number, public Parented<TeslaBLE> {
 public:
  using Run = error (*)(Vehicle &, const Context &, float);
  TeslaNumber(TeslaBLE *parent, const char *name, Run run, StateCategory group)
      : Parented(parent), name_(name), run_(run), group_(group) {}
  /// What the car allows right now. Higher requests are lowered to it. The slider doesn't follow it: Home Assistant only
  /// reads the range when it connects, and then rejects requests above an outdated maximum.
  void set_car_max(std::optional<float> max) {
    this->car_max_ = max.has_value() && *max >= this->traits.get_min_value() ? *max : INFINITY;
  }
  float limit(float value) const { return std::min(value, this->car_max_); }

 protected:
  void control(float value) override {
    value = this->limit(value);
    this->parent_->send({this->name_, Target::INFOTAINMENT,
                         [run = this->run_, value](Vehicle &v, const Context &ctx) { return run(v, ctx, value); },
                         this->group_});
  }
  const char *name_;
  Run run_;
  StateCategory group_;
  float car_max_{INFINITY};
};
#endif

#ifdef USE_SELECT
class TeslaSelect : public select::Select, public Parented<TeslaBLE> {
 public:
  using Run = error (*)(Vehicle &, const Context &, size_t);
  TeslaSelect(TeslaBLE *parent, const char *name, Run run, StateCategory group)
      : Parented(parent), name_(name), run_(run), group_(group) {}

 protected:
  void control(size_t index) override {
    this->parent_->send({this->name_, Target::INFOTAINMENT,
                         [run = this->run_, index](Vehicle &v, const Context &ctx) { return run(v, ctx, index); },
                         this->group_});
  }
  const char *name_;
  Run run_;
  StateCategory group_;
};
#endif

#ifdef USE_LOCK
class TeslaLock : public lock::Lock, public Parented<TeslaBLE> {
 public:
  TeslaLock(TeslaBLE *parent, Command lock, Command unlock) : Parented(parent), lock_(lock), unlock_(unlock) {}

 protected:
  void control(const lock::LockCall &call) override;
  Command lock_, unlock_;
};
#endif

#ifdef USE_COVER
class TeslaCover : public cover::Cover, public Parented<TeslaBLE> {
 public:
  /// Leave out close.run for a cover that can't be closed remotely.
  TeslaCover(TeslaBLE *parent, Command open, Command close) : Parented(parent), open_(open), close_(close) {}
  cover::CoverTraits get_traits() override { return {}; }
  void set_closure_state(VCSEC_ClosureState_E state);

 protected:
  void control(const cover::CoverCall &call) override;
  Command open_, close_;
  bool known_{false};
};
#endif

#ifdef USE_CLIMATE
class TeslaClimate : public climate::Climate, public Parented<TeslaBLE> {
 public:
  explicit TeslaClimate(TeslaBLE *parent);
  void set_climate_state(const VehicleData *data);

 protected:
  void control(const climate::ClimateCall &call) override;
  climate::ClimateTraits traits() override;
};
#endif

// ---- Publishing: only changes, because fast polling runs every second ----

#ifdef USE_SENSOR
void set_state(sensor::Sensor *entity, std::optional<float> value);
#endif
#ifdef USE_BINARY_SENSOR
void set_state(binary_sensor::BinarySensor *entity, std::optional<bool> value);
#endif
#ifdef USE_TEXT_SENSOR
void set_state(text_sensor::TextSensor *entity, const std::optional<std::string> &value);
#endif
#ifdef USE_NUMBER
void set_state(number::Number *entity, std::optional<float> value);
#endif
#ifdef USE_LOCK
void set_state(lock::Lock *entity, std::optional<bool> locked);
#endif
#ifdef USE_SELECT
void set_state(select::Select *entity, std::optional<size_t> value);
#endif
// ESPHome has no unknown state for switches and covers, so these keep their last one
#ifdef USE_SWITCH
inline void set_state(switch_::Switch *entity, std::optional<bool> value) {
  if (value.has_value())
    entity->publish_state(*value);
}
#endif
#ifdef USE_COVER
inline void set_state(TeslaCover *entity, std::optional<VCSEC_ClosureState_E> value) {
  if (value.has_value())
    entity->set_closure_state(*value);
}
#endif

/// Reads one value from the car's state with `get`, converts it, and gives it to the entity.
template<typename Entity, typename State, typename Get, typename Convert>
void update(Entity *entity, const State *state, Get get, Convert convert) {
  if (state != nullptr) {
    if (const auto value = get(*state)) {
      set_state(entity, convert(*value));
      return;
    }
  }
  set_state(entity, std::nullopt);
}

}  // namespace esphome::tesla_ble

#endif  // USE_ESP32
