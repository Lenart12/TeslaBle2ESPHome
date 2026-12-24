#include "entities.h"

#ifdef USE_ESP32

#include <ctime>

#include "esphome/core/controller_registry.h"
#include "esphome/core/log.h"

namespace esphome::tesla_ble {

ESPHOME_LOG_TAG(TAG, "tesla_ble.entities");

std::optional<VCSEC_ClosureState_E> windows_state(const CarServer_ClosuresState &state) {
  bool known = false;
  for (const auto &open :
       {TESLA_BLE_FIELD(state, window_open_driver_front), TESLA_BLE_FIELD(state, window_open_passenger_front),
        TESLA_BLE_FIELD(state, window_open_driver_rear), TESLA_BLE_FIELD(state, window_open_passenger_rear)}) {
    if (open.value_or(false))
      return VCSEC_ClosureState_E_CLOSURESTATE_OPEN;
    known = known || open.has_value();
  }
  return known ? std::optional(VCSEC_ClosureState_E_CLOSURESTATE_CLOSED) : std::nullopt;
}

std::optional<std::string> tire_warning(const CarServer_TirePressureState &state) {
  const struct {
    const char *name;
    std::optional<bool> soft, hard;
  } tires[] = {
#define TIRE(name, id) \
  {name, TESLA_BLE_FIELD(state, tpms_soft_warning_##id), TESLA_BLE_FIELD(state, tpms_hard_warning_##id)}
      TIRE("Front left", fl), TIRE("Front right", fr), TIRE("Rear left", rl), TIRE("Rear right", rr)};
#undef TIRE
  std::string text;
  bool known = false;
  for (const auto &tire : tires) {
    known = known || tire.soft.has_value() || tire.hard.has_value();
    if (tire.soft.value_or(false) || tire.hard.value_or(false))
      text += (text.empty() ? "" : ", ") + std::string(tire.name) + (tire.hard.value_or(false) ? " (serious)" : "");
  }
  if (!known)
    return std::nullopt;
  return text.empty() ? "None" : text;
}

std::string timestamp_to_string(int64_t seconds) {
  const time_t time = seconds;
  struct tm utc;
  char buffer[sizeof("2026-12-23T12:00:00+00:00")];
  gmtime_r(&time, &utc);
  return {buffer, strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S+00:00", &utc)};
}

static std::string time_of_day(int minutes) {
  char buffer[32];
  return {buffer, size_t(snprintf(buffer, sizeof(buffer), "%02d:%02d", minutes / 60, minutes % 60))};
}

template<typename Schedule>
static void add_schedule(std::string &text, const Schedule &schedule, const std::string &time) {
  static const char *const DAYS[] = {"Sun ", "Mon ", "Tue ", "Wed ", "Thu ", "Fri ", "Sat "};
  if (!schedule.enabled)
    return;
  if (!text.empty())
    text += ", ";
  if (schedule.name != nullptr && *schedule.name != '\0')
    text += std::string(schedule.name) + ": ";
  if (schedule.days_of_week == 0x7F) {
    text += "daily ";
  } else {
    for (int day = 0; day < 7; day++) {
      if (schedule.days_of_week & 1 << day)
        text += DAYS[day];
    }
  }
  text += (schedule.one_time ? "once " : "") + time;
}

std::string schedules_to_string(const CarServer_ChargeScheduleState &state) {
  std::string text;
  for (size_t i = 0; i < state.charge_schedules_count; i++) {
    const auto &schedule = state.charge_schedules[i];
    const auto start = time_of_day(schedule.start_time), end = time_of_day(schedule.end_time);
    add_schedule(text, schedule,
                 !schedule.end_enabled    ? "from " + start
                 : schedule.start_enabled ? start + "-" + end
                                          : "until " + end);
  }
  return text.empty() ? "None" : text;
}

std::string schedules_to_string(const CarServer_PreconditioningScheduleState &state) {
  std::string text;
  for (size_t i = 0; i < state.precondition_schedules_count; i++)
    add_schedule(text, state.precondition_schedules[i], time_of_day(state.precondition_schedules[i].precondition_time));
  return text.empty() ? "None" : text;
}

error open_trunk(Vehicle &vehicle, const Context &ctx) {
  const auto [status, err] = vehicle.BodyControllerState(ctx);
  if (err != nullptr)
    return err;
  if (!status.has_value())
    return ::tesla::protocol::ErrBadResponse;
  return is_open(status->closureStatuses.rearTrunk).value_or(false) ? nullptr : vehicle.OpenTrunk(ctx);
}

/// NAN stands for unknown, and isn't equal to itself.
static bool differs(float a, float b) { return a != b && !(std::isnan(a) && std::isnan(b)); }

#ifdef USE_LOCK
void TeslaLock::control(const lock::LockCall &call) {
  const auto &state = call.get_state();
  if (state.has_value())
    this->parent_->send(*state == lock::LOCK_STATE_LOCKED ? this->lock_ : this->unlock_);
}
#endif

#ifdef USE_COVER
void TeslaCover::control(const cover::CoverCall &call) {
  const auto &position = call.get_position();
  if (!position.has_value())
    return;
  const Command &command = *position == cover::COVER_CLOSED ? this->close_ : this->open_;
  if (command.run == nullptr) {
    ESP_LOGW(TAG, "%s: the car can't do this remotely", command.name);
    return;
  }
  this->parent_->send(command);
}

void TeslaCover::set_closure_state(VCSEC_ClosureState_E state) {
  const auto open = is_open(state);
  if (!open.has_value())
    return;
  const float position = *open ? cover::COVER_OPEN : cover::COVER_CLOSED;
  const auto operation = state == VCSEC_ClosureState_E_CLOSURESTATE_OPENING   ? cover::COVER_OPERATION_OPENING
                         : state == VCSEC_ClosureState_E_CLOSURESTATE_CLOSING ? cover::COVER_OPERATION_CLOSING
                                                                              : cover::COVER_OPERATION_IDLE;
  if (this->known_ && position == this->position && operation == this->current_operation)
    return;
  this->known_ = true;
  this->position = position;
  this->current_operation = operation;
  this->publish_state(false);
}
#endif

#ifdef USE_CLIMATE
// In the order of ClimateKeeperAction_E
static const char *const KEEPER_MODES[] = {"Normal", "Climate keeper", "Dog mode", "Camp mode"};

TeslaClimate::TeslaClimate(TeslaBLE *parent) : Parented(parent) { this->set_supported_custom_presets(KEEPER_MODES); }

climate::ClimateTraits TeslaClimate::traits() {
  climate::ClimateTraits traits;
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_AUTO});
  traits.set_visual_min_temperature(15);
  traits.set_visual_max_temperature(28);
  traits.set_visual_target_temperature_step(0.5);
  traits.set_visual_current_temperature_step(0.1);
  return traits;
}

void TeslaClimate::control(const climate::ClimateCall &call) {
  if (const auto &temperature = call.get_target_temperature(); temperature.has_value()) {
    this->parent_->send({"Set temperature", Target::INFOTAINMENT,
                         [t = *temperature](Vehicle &v, const Context &ctx) { return v.ChangeClimateTemp(ctx, t, t); },
                         StateCategory::Climate});
  }
  if (const auto &mode = call.get_mode(); mode.has_value()) {
    this->parent_->send({"Climate", Target::INFOTAINMENT,
                         [on = *mode != climate::CLIMATE_MODE_OFF](Vehicle &v, const Context &ctx) {
                           return on ? v.ClimateOn(ctx) : v.ClimateOff(ctx);
                         },
                         StateCategory::Climate});
  }
  for (size_t i = 0; i < std::size(KEEPER_MODES); i++) {
    if (call.get_custom_preset() != KEEPER_MODES[i])
      continue;
    this->parent_->send({"Climate keeper", Target::INFOTAINMENT,
                         [i](Vehicle &v, const Context &ctx) {
                           return v.SetClimateKeeperMode(ctx, ::tesla::vehicle::ClimateKeeperMode(i), false);
                         },
                         StateCategory::Climate});
  }
}

void TeslaClimate::set_climate_state(const VehicleData *data) {
  static const CarServer_ClimateState UNKNOWN{};
  const auto &state = data != nullptr ? data->climate_state : UNKNOWN;
  const float current = TESLA_BLE_FIELD(state, inside_temp_celsius).value_or(NAN);
  const float target = TESLA_BLE_FIELD(state, driver_temp_setting).value_or(NAN);
  bool changed = false;
  if (differs(current, this->current_temperature) || differs(target, this->target_temperature)) {
    this->current_temperature = current;
    this->target_temperature = target;
    changed = true;
  }
  if (const auto on = TESLA_BLE_FIELD(state, is_auto_conditioning_on)) {
    const auto mode = *on ? climate::CLIMATE_MODE_AUTO : climate::CLIMATE_MODE_OFF;
    changed = changed || mode != this->mode;
    this->mode = mode;
  }
  if (const auto keeper = TESLA_BLE_TYPE(state, climate_keeper_mode)) {
    const size_t index = *keeper == CarServer_ClimateState_ClimateKeeperMode_On_tag      ? 1
                         : *keeper == CarServer_ClimateState_ClimateKeeperMode_Dog_tag   ? 2
                         : *keeper == CarServer_ClimateState_ClimateKeeperMode_Party_tag ? 3
                                                                                         : 0;
    changed = this->set_custom_preset_(KEEPER_MODES[index]) || changed;
  }
  if (changed)
    this->publish_state();
}
#endif

#ifdef USE_SENSOR
void set_state(sensor::Sensor *entity, std::optional<float> value) {
  const float state = value.value_or(NAN), last = entity->has_state() ? entity->get_raw_state() : NAN;
  if (differs(state, last))
    entity->publish_state(state);
}
#endif

#ifdef USE_BINARY_SENSOR
void set_state(binary_sensor::BinarySensor *entity, std::optional<bool> value) {
  if (value.has_value()) {
    entity->publish_state(*value);
  } else {
    entity->invalidate_state();
  }
}
#endif

#ifdef USE_TEXT_SENSOR
void set_state(text_sensor::TextSensor *entity, const std::optional<std::string> &value) {
  if (value.has_value()) {
    if (!entity->has_state() || entity->get_raw_state() != *value)
      entity->publish_state(*value);
  } else if (entity->has_state()) {  // ESPHome has no method for this
    entity->set_has_state(false);
#ifdef USE_CONTROLLER_REGISTRY
    ControllerRegistry::notify_text_sensor_update(entity);
#endif
  }
}
#endif

#ifdef USE_SELECT
void set_state(select::Select *entity, std::optional<size_t> value) {
  if (value.has_value() && entity->has_index(*value)) {
    if (!entity->has_state() || entity->active_index() != *value)
      entity->publish_state(*value);
  } else if (entity->has_state()) {
    entity->set_has_state(false);
#ifdef USE_CONTROLLER_REGISTRY
    ControllerRegistry::notify_select_update(entity);
#endif
  }
}
#endif

#ifdef USE_NUMBER
void set_state(number::Number *entity, std::optional<float> value) {
  const float state = value.value_or(NAN), last = entity->has_state() ? entity->state : NAN;
  if (differs(state, last))
    entity->publish_state(state);
}
#endif

#ifdef USE_LOCK
void set_state(lock::Lock *entity, std::optional<bool> locked) {
  entity->publish_state(!locked.has_value() ? lock::LOCK_STATE_NONE
                        : *locked           ? lock::LOCK_STATE_LOCKED
                                            : lock::LOCK_STATE_UNLOCKED);
}
#endif

}  // namespace esphome::tesla_ble

#endif  // USE_ESP32
