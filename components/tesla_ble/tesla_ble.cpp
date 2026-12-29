#include "entities.h"

#ifdef USE_ESP32

#include <esp_pthread.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <pthread.h>

#include "esphome/core/log.h"
#include "go/log.h"

namespace esphome::tesla_ble {

ESPHOME_LOG_TAG(TAG, "tesla_ble");

static void log_library_message(::tesla::log::Level level, const char *message) {
  switch (level) {
    case ::tesla::log::Level::ERROR:
    case ::tesla::log::Level::WARNING:
      ESP_LOGW(TAG, "%s", message);
      break;
    case ::tesla::log::Level::INFO:  // several lines per poll
      ESP_LOGV(TAG, "%s", message);
      break;
    case ::tesla::log::Level::DEBUG:
      ESP_LOGVV(TAG, "%s", message);
      break;
  }
}

TeslaBLE::TeslaBLE(const std::string &vin, TeslaBLEClient *client)
    : client_(client), worker_(vin, client, this), key_hash_(fnv1_hash("tesla_ble_key_" + vin)),
      car_key_hash_(fnv1_hash("tesla_ble_car_" + vin)),
      legacy_counter_hash_(fnv1_hash("tesla_ble_ctr_" + vin)) {
  client->set_parent(this);
  client->set_worker(&this->worker_);
}

void TeslaBLE::setup() {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERY_VERBOSE
  ::tesla::log::SetHandler(log_library_message, ::tesla::log::Level::DEBUG);
#elif ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  ::tesla::log::SetHandler(log_library_message, ::tesla::log::Level::INFO);
#else
  ::tesla::log::SetHandler(log_library_message, ::tesla::log::Level::WARNING);
#endif

  this->key_preference_ = global_preferences->make_preference<StoredKey>(this->key_hash_, true);
  if (StoredKey key; this->key_preference_.load(&key))
    this->worker_.stored_key.assign(key.begin(), key.end());
  this->car_key_preference_ = global_preferences->make_preference<StoredCarKey>(this->car_key_hash_, true);
  if (StoredCarKey key; this->car_key_preference_.load(&key))
    this->worker_.car_key.assign(key.begin(), key.end());
  this->legacy_counter_preference_ = global_preferences->make_preference<uint32_t>(this->legacy_counter_hash_, true);
  if (uint32_t counter = 0; this->legacy_counter_preference_.load(&counter))
    this->worker_.legacy_counter = counter;

#ifdef USE_BINARY_SENSOR
  if (this->connection_status_binary_sensor_ != nullptr)
    this->connection_status_binary_sensor_->publish_initial_state(false);
#endif
#ifdef USE_TEXT_SENSOR
  if (this->local_name_text_sensor_ != nullptr)
    this->local_name_text_sensor_->publish_state(this->client_->get_local_name());
#endif

  esp_pthread_cfg_t config = esp_pthread_get_default_config();
  config.stack_size = WORKER_STACK_SIZE;
  config.prio = uxTaskPriorityGet(nullptr);  // like the main loop, so that it can't starve it
  config.thread_name = "tesla_ble";
  pthread_t thread;
  const auto run = [](void *worker) -> void * {
    static_cast<CarWorker *>(worker)->run();
    return nullptr;
  };
  if (esp_pthread_set_cfg(&config) != ESP_OK || pthread_create(&thread, nullptr, run, &this->worker_) != 0)
    this->mark_failed(LOG_STR("Not enough memory for the worker thread"));
  config = esp_pthread_get_default_config();  // the settings also apply to later threads of the main loop
  esp_pthread_set_cfg(&config);
}

void TeslaBLE::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Tesla BLE:\n"
                "  Name: %s\n"
                "  Key: %s\n"
                "  Streaming: %s",
                this->client_->get_local_name(), this->worker_.stored_key.empty() ? "none yet" : "stored",
                YESNO(this->worker_.streaming));
}

void TeslaBLE::send(Operation &&operation) {
  const char *name = operation.name;
  ESP_LOGD(TAG, "Command: %s", name);
  if (!this->worker_.send(std::move(operation)))
    this->error_(std::string(name) + ": too many commands are waiting");
}

void TeslaBLE::pair() {
  ESP_LOGI(TAG, "Tap a key card on the center console and confirm on the car's screen");
  if (!this->worker_.pair())
    this->error_("Pair: too many commands are waiting");
}

void TeslaBLE::set_passive_entry(bool enabled) {
  ESP_LOGI(TAG, "Passive entry: %s", ONOFF(enabled));
  this->worker_.set_passive_entry(enabled);
}

void TeslaBLE::error_(const std::string &message) {
  ESP_LOGW(TAG, "%s", message.c_str());
  this->status_set_warning();
  this->on_error_.call(message);
}

void TeslaBLE::on_rssi(int8_t rssi) {
#ifdef USE_SENSOR
  if (this->rssi_sensor_ != nullptr)
    set_state(this->rssi_sensor_, rssi);
#endif
}

// Entities belong to the main loop, so everything below hands over to it.

void TeslaBLE::on_car_connected(bool connected) {
  this->defer([this, connected]() {
    ESP_LOGI(TAG, "%s", connected ? "Connected to the car" : "The car is offline");
#ifdef USE_BINARY_SENSOR
    if (this->connection_status_binary_sensor_ != nullptr)
      this->connection_status_binary_sensor_->publish_state(connected);
#endif
#ifdef USE_TEXT_SENSOR
    if (connected && this->mac_address_text_sensor_ != nullptr)
      this->mac_address_text_sensor_->publish_state(this->client_->address_str());
#endif
#ifdef USE_SENSOR
    if (!connected && this->rssi_sensor_ != nullptr)
      set_state(this->rssi_sensor_, std::nullopt);
#endif
    if (connected) {
      this->on_connect_.call();
    } else {
      this->on_disconnect_.call();
    }
  });
}

void TeslaBLE::on_body_status(const BodyStatus *status) {
  this->defer([this, status = status == nullptr ? std::optional<BodyStatus>() : std::optional(*status)]() {
    for (auto listener : this->body_listeners_)
      listener(status.has_value() ? &*status : nullptr);
  });
}

void TeslaBLE::on_vehicle_data(StateCategory category, std::shared_ptr<const VehicleData> data) {
  this->defer([this, category, data = std::move(data)]() {
    for (const auto &[wanted, listener] : this->data_listeners_) {
      if (wanted == category)
        listener(data.get());
    }
  });
}

void TeslaBLE::on_poll_success() {
  this->defer([this]() {
    this->poll_error_.clear();
    this->status_clear_warning();
#ifdef USE_SENSOR
    if (this->rssi_sensor_ != nullptr)
      this->client_->read_rssi();
#endif
  });
}

void TeslaBLE::on_poll_error(const std::string &message) {
  this->defer([this, message]() {
    if (message == this->poll_error_)
      return;
    this->poll_error_ = message;
    this->error_(message);
  });
}

void TeslaBLE::on_command_error(const std::string &message) {
  this->defer([this, message]() { this->error_(message); });
}

void TeslaBLE::on_new_key(const bytes &key) {
  StoredKey stored;
  std::copy_n(key.begin(), stored.size(), stored.begin());
  this->defer([this, stored]() {
    if (this->key_preference_.save(&stored) && global_preferences->sync()) {
      this->worker_.stored_key.assign(stored.begin(), stored.end());  // for dump_config(). The worker is done with it
      ESP_LOGI(TAG, "Created a new key. Press Pair to add it to the car");
    } else {
      this->error_("Could not save the key, so pairing will be lost after a restart");
    }
  });
}

void TeslaBLE::on_car_key(const bytes &key) {
  StoredCarKey stored;
  std::copy_n(key.begin(), stored.size(), stored.begin());
  this->defer([this, stored]() {
    if (!this->car_key_preference_.save(&stored) || !global_preferences->sync())
      this->error_("Could not save the car's key, so another car could pose as yours after a restart");
  });
}

void TeslaBLE::on_legacy_counter(uint32_t counter) {
  this->defer([this, counter]() {
    if (!this->legacy_counter_preference_.save(&counter) || !global_preferences->sync())
      ESP_LOGW(TAG, "Could not save passive entry counter");
  });
}

}  // namespace esphome::tesla_ble

#endif  // USE_ESP32
