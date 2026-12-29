#pragma once

#ifdef USE_ESP32

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "car_worker.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "tesla_ble_client.h"

#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif

namespace esphome::tesla_ble {

/// The most used was 4060 bytes, on an ESP32.
constexpr uint32_t WORKER_STACK_SIZE = 8192;

/// A command without arguments, as generated from entities.yaml.
struct Command {
  const char *name;
  Target target;
  error (*run)(Vehicle &, const Context &);
  std::optional<StateCategory> group{};

  operator Operation() const { return {this->name, this->target, this->run, this->group}; }
};

/// One car.
class TeslaBLE : public Component, public CarEvents {
#ifdef USE_BINARY_SENSOR
  SUB_BINARY_SENSOR(connection_status)
#endif
#ifdef USE_SENSOR
  SUB_SENSOR(rssi)
#endif
#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(local_name)
  SUB_TEXT_SENSOR(mac_address)
#endif

 public:
  using BodyListener = void (*)(const BodyStatus *);
  using DataListener = void (*)(const VehicleData *);

  TeslaBLE(const std::string &vin, TeslaBLEClient *client);

  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_BLUETOOTH; }

  void set_role(Keys_Role role) { this->worker_.role = role; }
  void set_fast_poll_time(uint32_t ms) { this->worker_.fast_time = std::chrono::milliseconds(ms); }
  void set_unknown_while_asleep(bool unknown) { this->worker_.unknown_while_asleep = unknown; }
  void set_streaming(bool enabled) { this->worker_.streaming = enabled; }
  void set_body_polling(uint32_t interval, uint32_t charging_interval, bool fast) {
    this->set_polling_(this->worker_.body, interval, charging_interval, fast);
  }
  void set_polling(StateCategory category, uint32_t interval, uint32_t charging_interval, bool fast) {
    this->set_polling_(this->worker_.groups[size_t(category)], interval, charging_interval, fast);
  }

  /// Listeners get nullptr when the state is unknown.
  void add_body_listener(BodyListener listener) { this->body_listeners_.push_back(listener); }
  void add_data_listener(StateCategory category, DataListener listener) {
    this->worker_.groups[size_t(category)].enabled = true;
    this->data_listeners_.push_back({category, listener});
  }
  template<typename F> void add_on_connect_callback(F &&callback) { this->on_connect_.add(std::forward<F>(callback)); }
  template<typename F> void add_on_disconnect_callback(F &&callback) {
    this->on_disconnect_.add(std::forward<F>(callback));
  }
  template<typename F> void add_on_error_callback(F &&callback) { this->on_error_.add(std::forward<F>(callback)); }

  void send(Operation &&operation);
  /// Asks the car to add this device's key. Confirm with a key card on the center console.
  void pair();
  /// Enables or disables answering the car's passive-entry authentication requests.
  void set_passive_entry(bool enabled);

  void on_rssi(int8_t rssi);

  // Called by the worker
  void on_car_connected(bool connected) override;
  void on_body_status(const BodyStatus *status) override;
  void on_vehicle_data(StateCategory category, std::shared_ptr<const VehicleData> data) override;
  void on_poll_success() override;
  void on_poll_error(const std::string &message) override;
  void on_command_error(const std::string &message) override;
  void on_new_key(const bytes &key) override;
  void on_car_key(const bytes &key) override;
  void on_legacy_counter(uint32_t counter) override;

 protected:
  using StoredKey = std::array<uint8_t, 32>;
  using StoredCarKey = std::array<uint8_t, 65>;

  static void set_polling_(PollGroup &group, uint32_t interval, uint32_t charging_interval, bool fast) {
    group.interval = std::chrono::milliseconds(interval);
    group.charging_interval = std::chrono::milliseconds(charging_interval);
    group.fast = fast;
  }
  void error_(const std::string &message);

  TeslaBLEClient *client_;
  CarWorker worker_;
  ESPPreferenceObject key_preference_, car_key_preference_, legacy_counter_preference_;
  uint32_t key_hash_, car_key_hash_, legacy_counter_hash_;
  std::vector<BodyListener> body_listeners_;
  std::vector<std::pair<StateCategory, DataListener>> data_listeners_;
  LazyCallbackManager<void()> on_connect_;
  LazyCallbackManager<void()> on_disconnect_;
  LazyCallbackManager<void(std::string)> on_error_;
  std::string poll_error_;  // so that a repeating one is reported once
};

}  // namespace esphome::tesla_ble

#endif  // USE_ESP32
