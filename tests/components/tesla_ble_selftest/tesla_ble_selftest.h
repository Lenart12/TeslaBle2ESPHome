#pragma once

#include <atomic>
#include <map>

#include "car_worker.h"
#include "esphome/components/tesla_ble/entities.h"
#include "esphome/core/component.h"
#include "test/verifier.h"

namespace esphome::tesla_ble_selftest {

using namespace esphome::tesla_ble;
using ::tesla::ByteView;  // ESPHome has one too

class SelfTest : public Component, public ::tesla::ble::Client, public CarEvents {
 public:
  explicit SelfTest(TeslaBLE *hub) : hub_(hub) {}
  void setup() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

  ::tesla::error WriteCharacteristic(const Context &ctx, ByteView data) override;
  void CancelConnection() override {}

  void on_car_connected(bool connected) override { this->connected_ = connected; }
  void on_body_status(const BodyStatus *status) override {}
  void on_vehicle_data(StateCategory category, std::shared_ptr<const VehicleData> data) override;
  void on_poll_success() override;
  void on_poll_error(const std::string &message) override { this->on_command_error(message); }
  void on_command_error(const std::string &message) override;
  void on_new_key(const bytes &key) override {}
  void on_car_key(const bytes &key) override {}

 protected:
  void start_();
  void report_();
  /// Whether the charging current follows the car's limit.
  static bool check_limit_();
  /// Whether the text sensor shows the timestamp that start_() gave to the hub.
  static bool check_text_();
  /// The car's side: handles one complete message.
  void car_receive_(const bytes &message);
  void car_send_(const ::tesla::universal::RoutableMessage &message);

  TeslaBLE *hub_;
  CarWorker worker_{"5YJ30123456789ABC", this, this};
  bytes incoming_;
  std::map<::tesla::universal::Domain, std::shared_ptr<::tesla::authentication::NativeECDHKey>> keys_;
  std::map<::tesla::universal::Domain, std::unique_ptr<::tesla::authentication::Verifier>> verifiers_;
  std::atomic<bool> connected_{false};
  std::atomic<uint32_t> polls_{0}, values_{0}, commands_{0}, errors_{0}, stack_free_{0};
  uint32_t heap_before_{0};
  int waits_{0};
  bool limit_ok_{false};
};

}  // namespace esphome::tesla_ble_selftest
