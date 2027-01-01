#include "tesla_ble_client.h"

#ifdef USE_ESP32

#ifdef USE_TESLA_BLE_DEBUG
#include <cstdio>
#endif

#include "esphome/core/log.h"
#include "tesla_ble.h"

namespace esphome::tesla_ble {

ESPHOME_LOG_TAG(TAG, "tesla_ble.client");

static constexpr uint32_t LINK_TIMEOUT_MS = 10000;
static constexpr auto WRITE_TIMEOUT = std::chrono::milliseconds(2500);  // the car usually confirms within 0.25 s
static constexpr uint8_t MAX_FAILED_WRITES = 3;
// The library tries again after the first one, but not after the second one, because the car may have got the message
static const ::tesla::error ERR_WRITE_FAILED = ::tesla::protocol::NewError("could not write to the car", false, true);
static const ::tesla::error ERR_WRITE_UNCONFIRMED =
    ::tesla::protocol::NewError("the car did not confirm a write", true, true);

void TeslaBLEClient::dump_config() {
  ESP_LOGCONFIG(TAG, "Tesla BLE client:");
  BLEClientBase::dump_config();
}

bool TeslaBLEClient::parse_device(const espbt::ESPBTDevice &device) {
  // The name often comes only in the scan response, so a known address is enough afterwards
  if (this->state() == espbt::ClientState::IDLE && device.get_name() == this->local_name_) {
    this->set_address(device.address_uint64());
    this->set_auto_connect(true);
  }
  return BLEClientBase::parse_device(device);
}

void TeslaBLEClient::set_state(espbt::ClientState state) {
  BLEClientBase::set_state(state);
  if (state == espbt::ClientState::DISCOVERED)
    this->worker_->beacon();
  if (this->link_up_ && state != espbt::ClientState::ESTABLISHED) {
    this->link_up_ = false;
    this->worker_->link_down();  // first, so that the worker knows why the write failed
    this->write_done_.TrySend(::tesla::error(ERR_WRITE_UNCONFIRMED));
  }
}

bool TeslaBLEClient::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                         esp_ble_gattc_cb_param_t *param) {
  if (!BLEClientBase::gattc_event_handler(event, gattc_if, param))
    return false;
  switch (event) {
    case ESP_GATTC_SEARCH_CMPL_EVT:
      this->discovered_();
      break;
    case ESP_GATTC_WRITE_DESCR_EVT:  // the base class subscribed to notifications
      if (param->write.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "Could not subscribe to the car's messages: status %d", param->write.status);
#ifdef USE_TESLA_BLE_DEBUG
        if (this->parent_ != nullptr)
          this->parent_->on_debug_client_error("ble_sub status=" + std::to_string(param->write.status));
#endif
        this->disconnect();
        break;
      }
      this->release_services();
      this->link_up_ = true;
      this->failed_writes_ = 0;
      this->worker_->link_up(this->mtu_);
      break;
    case ESP_GATTC_NOTIFY_EVT:
      if (this->link_up_ && param->notify.handle == this->from_vehicle_handle_)
        this->worker_->receive({param->notify.value, param->notify.value_len});
      break;
    case ESP_GATTC_WRITE_CHAR_EVT:
      if (param->write.handle != this->to_vehicle_handle_)
        break;
      if (param->write.status == ESP_GATT_OK) {
        this->failed_writes_ = 0;
        this->write_done_.TrySend(nullptr);
        break;
      }
      ESP_LOGW(TAG, "Write failed: status %d", param->write.status);
#ifdef USE_TESLA_BLE_DEBUG
      if (this->parent_ != nullptr)
        this->parent_->on_debug_client_error("ble_write status=" + std::to_string(param->write.status));
#endif
      // A lost link also ends a write with ESP_GATT_ERROR
      this->write_failed_(param->write.status == ESP_GATT_ERROR ? ERR_WRITE_UNCONFIRMED : ERR_WRITE_FAILED);
      break;
#ifdef USE_TESLA_BLE_DEBUG
    case ESP_GATTC_DISCONNECT_EVT:
      if (this->parent_ != nullptr) {
        char buf[32];
        snprintf(buf, sizeof(buf), "ble_disc 0x%02x", unsigned(param->disconnect.reason));
        this->parent_->on_debug_client_event(buf);
      }
      break;
#endif
    default:
      break;
  }
  return true;
}

void TeslaBLEClient::discovered_() {
  const auto service = espbt::ESPBTUUID::from_raw(::tesla::ble::vehicleServiceUUID);
  auto *to_vehicle = this->get_characteristic(service, espbt::ESPBTUUID::from_raw(::tesla::ble::toVehicleUUID));
  auto *from_vehicle = this->get_characteristic(service, espbt::ESPBTUUID::from_raw(::tesla::ble::fromVehicleUUID));
  if (to_vehicle == nullptr || from_vehicle == nullptr) {
    ESP_LOGW(TAG, "%s is not a Tesla", this->address_str());
    this->disconnect();
    return;
  }
  this->to_vehicle_handle_ = to_vehicle->handle;
  this->from_vehicle_handle_ = from_vehicle->handle;
  if (esp_err_t err = this->register_for_notify(this->from_vehicle_handle_); err != ESP_OK) {
    ESP_LOGW(TAG, "Could not register for notifications: %s", esp_err_to_name(err));
#ifdef USE_TESLA_BLE_DEBUG
    if (this->parent_ != nullptr)
      this->parent_->on_debug_client_error(std::string("ble_notify ") + esp_err_to_name(err));
#endif
    this->disconnect();
    return;
  }
  // The base class only logs if it fails to subscribe
  this->set_timeout("link", LINK_TIMEOUT_MS, [this]() {
    if (!this->link_up_ && this->state() == espbt::ClientState::ESTABLISHED) {
      ESP_LOGW(TAG, "Timed out while subscribing to the car's messages");
#ifdef USE_TESLA_BLE_DEBUG
      if (this->parent_ != nullptr)
        this->parent_->on_debug_client_error("ble_sub timeout");
#endif
      this->disconnect();
    }
  });
}

void TeslaBLEClient::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  BLEClientBase::gap_event_handler(event, param);
  if (event == ESP_GAP_BLE_READ_RSSI_COMPLETE_EVT && this->check_addr(param->read_rssi_cmpl.remote_addr) &&
      param->read_rssi_cmpl.status == ESP_BT_STATUS_SUCCESS)
    this->parent_->on_rssi(param->read_rssi_cmpl.rssi);
}

void TeslaBLEClient::read_rssi() {
  if (this->link_up_)
    esp_ble_gap_read_rssi(this->remote_bda_);
}

// ctx is ignored on purpose. Stopping halfway through a message would garble the next one.
::tesla::error TeslaBLEClient::WriteCharacteristic(const ::tesla::go::Context &ctx, ::tesla::ByteView data) {
  this->write_done_.Clear();
  this->run_later([this, copy = std::vector<uint8_t>(data.begin(), data.end())]() { this->write_(copy); });
  if (::tesla::go::Select(nullptr, this->write_done_, ::tesla::go::After(WRITE_TIMEOUT)) == 0)
    return *this->write_done_.TryRecv();
#ifdef USE_TESLA_BLE_DEBUG
  if (this->parent_ != nullptr)
    this->parent_->on_debug_client_error("ble_write timeout");
#endif
  this->CancelConnection();
  return ERR_WRITE_UNCONFIRMED;
}

void TeslaBLEClient::write_(const std::vector<uint8_t> &data) {
  if (!this->link_up_) {
    this->write_done_.TrySend(::tesla::error(::tesla::protocol::ErrNotConnected));
    return;
  }
  esp_err_t err = esp_ble_gattc_write_char(this->gattc_if_, this->conn_id_, this->to_vehicle_handle_, data.size(),
                                           const_cast<uint8_t *>(data.data()), ESP_GATT_WRITE_TYPE_RSP,
                                           ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Write failed: %s", esp_err_to_name(err));
#ifdef USE_TESLA_BLE_DEBUG
    if (this->parent_ != nullptr)
      this->parent_->on_debug_client_error(std::string("ble_write ") + esp_err_to_name(err));
#endif
    this->write_failed_(ERR_WRITE_FAILED);
  }
}

/// If writes keep failing, only a new link helps, for example after the car restarted its Bluetooth.
void TeslaBLEClient::write_failed_(const ::tesla::error &err) {
  this->write_done_.TrySend(::tesla::error(err));
  if (++this->failed_writes_ >= MAX_FAILED_WRITES)
    this->disconnect();
}

void TeslaBLEClient::CancelConnection() {
  this->run_later([this]() {
    if (this->link_up_)
      this->disconnect();
  });
}

}  // namespace esphome::tesla_ble

#endif  // USE_ESP32
