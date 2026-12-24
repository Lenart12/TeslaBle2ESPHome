#pragma once

#ifdef USE_ESP32

#include <string>
#include <vector>

#include "esphome/components/esp32_ble_client/ble_client_base.h"
#include "pkg/connector/ble/ble.h"

namespace esphome::tesla_ble {

namespace espbt = esphome::esp32_ble_tracker;

class CarWorker;
class TeslaBLE;

/// The BLE link to one car, which it finds by the name derived from the VIN.
class TeslaBLEClient : public esp32_ble_client::BLEClientBase, public ::tesla::ble::Client {
 public:
  void set_parent(TeslaBLE *parent) { this->parent_ = parent; }
  void set_local_name(const char *local_name) { this->local_name_ = local_name; }
  const char *get_local_name() const { return this->local_name_; }
  void set_worker(CarWorker *worker) { this->worker_ = worker; }
  void read_rssi();

  void dump_config() override;
  bool parse_device(const espbt::ESPBTDevice &device) override;
  bool gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;
  void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) override;
  void set_state(espbt::ClientState state) override;

  // Called by the worker
  ::tesla::error WriteCharacteristic(const ::tesla::go::Context &ctx, ::tesla::ByteView data) override;
  void CancelConnection() override;

 protected:
  void discovered_();
  void write_(const std::vector<uint8_t> &data);
  void write_failed_(const ::tesla::error &err);

  TeslaBLE *parent_{nullptr};
  CarWorker *worker_{nullptr};
  const char *local_name_{""};
  ::tesla::go::Chan<::tesla::error> write_done_{1};
  uint16_t to_vehicle_handle_{0};
  uint16_t from_vehicle_handle_{0};
  uint8_t failed_writes_{0};  // in a row
  bool link_up_{false};
};

}  // namespace esphome::tesla_ble

#endif  // USE_ESP32
