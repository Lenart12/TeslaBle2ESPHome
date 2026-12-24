#include "tesla_ble_selftest.h"

#include <cinttypes>

#include <esp_heap_caps.h>
#include <esp_pthread.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <pthread.h>

#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "test/verifier.cpp"  // the library doesn't build its tests

namespace esphome::tesla_ble_selftest {

ESPHOME_LOG_TAG(TAG, "selftest");

namespace authentication = ::tesla::authentication;
namespace carserver = ::tesla::carserver;
namespace proto = ::tesla::proto;
namespace universal = ::tesla::universal;
namespace vcsec = ::tesla::vcsec;

static constexpr uint32_t CAPS = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

void SelfTest::setup() {
  this->set_timeout(3000, [this]() { this->start_(); });
}

bool SelfTest::check_limit_() {
  for (auto *entity : App.get_numbers()) {
    const std::string name = LOG_STR_ARG(entity->get_log_name());
    if (name == "Charge limit" && entity->traits.get_max_value() != 100)
      return false;
    if (name != "Charging current limit")
      continue;
    auto *number = static_cast<TeslaNumber *>(entity);
    const auto top = [number]() { return number->traits.get_max_value(); };
    bool ok = top() == 48 && number->limit(40) == 40;  // the car hasn't said anything yet
    number->set_car_max(16);
    ok = ok && top() == 48 && number->limit(40) == 16;
    number->set_car_max(32);
    ok = ok && top() == 48 && number->limit(40) == 32;
    number->set_car_max(0);
    ok = ok && number->limit(32) == 32;
    number->set_car_max(std::nullopt);
    return ok && number->limit(32) == 32;
  }
  return false;
}

bool SelfTest::check_text_() {
  for (auto *entity : App.get_text_sensors()) {
    if (std::string(LOG_STR_ARG(entity->get_log_name())) == "Charging data updated")
      return entity->state == "2026-12-23T04:26:40+00:00";
  }
  return false;
}

void SelfTest::start_() {
  auto data = std::make_shared<VehicleData>();
  data->has_charge_state = data->charge_state.has_timestamp = true;
  data->charge_state.timestamp.seconds = 1798000000;
  this->hub_->on_vehicle_data(StateCategory::Charge, std::move(data));
  this->limit_ok_ = check_limit_();
  if (!this->limit_ok_)
    ESP_LOGE(TAG, "The charging current doesn't follow the car's limit");
  this->heap_before_ = heap_caps_get_free_size(CAPS);
  this->worker_.body.interval = this->worker_.body.charging_interval = std::chrono::milliseconds(200);
  for (auto &group : this->worker_.groups) {
    group.interval = group.charging_interval = std::chrono::milliseconds(200);
    group.enabled = true;
  }
  this->worker_.poll_timeout = std::chrono::seconds(60);  // QEMU can be slow
  esp_pthread_cfg_t config = esp_pthread_get_default_config();
  config.stack_size = WORKER_STACK_SIZE;
  config.prio = uxTaskPriorityGet(nullptr);
  esp_pthread_set_cfg(&config);
  pthread_t thread;
  const auto run = [](void *worker) -> void * {
    static_cast<CarWorker *>(worker)->run();
    return nullptr;
  };
  if (pthread_create(&thread, nullptr, run, &this->worker_) != 0) {
    ESP_LOGE(TAG, "SELFTEST FAIL: no thread");
    return;
  }
  this->worker_.link_up(247);
  this->set_interval(1000, [this]() {
    this->worker_.send({"Lock", Target::BODY, [this](Vehicle &v, const Context &ctx) {
                          auto err = v.Lock(ctx);
                          this->commands_ += err == nullptr;
                          return err;
                        }});
    this->worker_.send({"Seat heater", Target::INFOTAINMENT, [this](Vehicle &v, const Context &ctx) {
                          using namespace ::tesla::vehicle;
                          auto err = v.SetSeatHeater(ctx, {{SeatPosition::FrontLeft, Level::High}});
                          this->commands_ += err == nullptr;
                          return err;
                        }});
  });
  this->set_interval(5000, [this]() { this->report_(); });
}

void SelfTest::report_() {
  if (this->polls_ == 0 && this->errors_ == 0 && ++this->waits_ < 6)
    return;  // still busy with the first key exchange
  const bool text_ok = check_text_();
  if (!text_ok)
    ESP_LOGE(TAG, "The timestamp's text sensor is wrong");
  const bool ok = text_ok && this->connected_ && this->polls_ > 0 && this->values_ >= 4 && this->commands_ >= 2 &&
                  this->errors_ == 0 && this->limit_ok_;
  ESP_LOGI(TAG,
           "SELFTEST %s: %" PRIu32 " polls, %" PRIu32 " states, %" PRIu32 " commands, %" PRIu32
           " errors, peak stack %" PRIu32 " of %" PRIu32 ", worker and car use %" PRIu32 " bytes, lowest free heap %u",
           ok ? "PASS" : "FAIL", this->polls_.load(), this->values_.load(), this->commands_.load(),
           this->errors_.load(), WORKER_STACK_SIZE - this->stack_free_.load(), WORKER_STACK_SIZE,
           this->heap_before_ - uint32_t(heap_caps_get_free_size(CAPS)),
           unsigned(heap_caps_get_minimum_free_size(CAPS)));
}

// ---- On the worker's thread ----

::tesla::error SelfTest::WriteCharacteristic(const Context &ctx, ByteView data) {
  this->defer([this, copy = bytes(data.begin(), data.end())]() {
    this->incoming_.insert(this->incoming_.end(), copy.begin(), copy.end());
    const size_t size = this->incoming_.size() < 2 ? SIZE_MAX : this->incoming_[0] << 8 | this->incoming_[1];
    if (this->incoming_.size() - 2 < size)
      return;
    const bytes message(this->incoming_.begin() + 2, this->incoming_.begin() + 2 + size);
    this->incoming_.clear();
    this->car_receive_(message);
  });
  return nullptr;
}

void SelfTest::on_vehicle_data(StateCategory category, std::shared_ptr<const VehicleData> data) {
  if (data != nullptr && (category != StateCategory::Charge ||
                          data->charge_state.optional_usable_battery_level.usable_battery_level == 77))
    this->values_++;
}

void SelfTest::on_poll_success() {
  this->polls_++;
  this->stack_free_ = uxTaskGetStackHighWaterMark(nullptr);
}

void SelfTest::on_command_error(const std::string &message) {
  this->errors_++;
  ESP_LOGE(TAG, "%s", message.c_str());
}

// ---- The simulated car, on the main loop ----

void SelfTest::car_send_(const universal::RoutableMessage &message) {
  bytes data = proto::Marshal(message).first;
  const uint8_t size[] = {uint8_t(data.size() >> 8), uint8_t(data.size())};
  data.insert(data.begin(), size, size + 2);
  for (size_t sent = 0; sent < data.size(); sent += 244)
    this->worker_.receive(ByteView(data).subspan(sent, std::min<size_t>(244, data.size() - sent)));
}

void SelfTest::car_receive_(const bytes &data) {
  universal::RoutableMessage request, reply;
  if (proto::Unmarshal(data, &request) != nullptr) {
    ESP_LOGE(TAG, "SELFTEST FAIL: bad message");
    return;
  }
  const auto domain = universal::ToDomain(request);
  universal::SetRoutingAddress(&reply.has_to_destination, &reply.to_destination,
                               proto::GetBytes(request.from_destination.sub_destination.routing_address));
  universal::SetDomain(&reply.has_from_destination, &reply.from_destination, domain);
  proto::SetBytes(reply.request_uuid, proto::GetBytes(request.uuid));

  auto &verifier = this->verifiers_[domain];
  if (request.which_payload == UniversalMessage_RoutableMessage_session_info_request_tag) {
    auto &key = this->keys_[domain];
    if (key == nullptr)
      key = authentication::NewECDHPrivateKey().first;
    verifier = authentication::NewVerifier(*key, ::tesla::AsBytes("5YJ30123456789ABC"), domain,
                                           proto::GetBytes(request.payload.session_info_request.public_key))
                   .first;
    verifier->SetSessionInfo(proto::GetBytes(request.uuid), &reply);
    this->car_send_(reply);
    return;
  }

  if (universal::GetSignatureData(request) == nullptr) {
    vcsec::FromVCSECMessage status;
    status.which_sub_message = VCSEC_FromVCSECMessage_vehicleStatus_tag;
    status.sub_message.vehicleStatus.vehicleSleepStatus = VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
    universal::SetProtobufMessageAsBytes(&reply, proto::Marshal(status).first);
    this->car_send_(reply);
    return;
  }

  auto [plaintext, err] = verifier->Verify(request);
  if (err != nullptr) {
    ESP_LOGE(TAG, "SELFTEST FAIL: the car rejected a command: %s", err->String().c_str());
    return;
  }
  if (domain == UniversalMessage_Domain_DOMAIN_VEHICLE_SECURITY) {
    universal::SetProtobufMessageAsBytes(&reply, bytes{});
  } else {
    auto response = std::make_unique<carserver::Response>();
    response->has_actionStatus = true;
    response->which_response_msg = CarServer_Response_vehicleData_tag;
    auto &vehicle = response->response_msg.vehicleData;
    vehicle.has_charge_state = vehicle.has_climate_state = true;
    vehicle.charge_state.which_optional_usable_battery_level = CarServer_ChargeState_usable_battery_level_tag;
    vehicle.charge_state.optional_usable_battery_level.usable_battery_level = 77;
    universal::SetProtobufMessageAsBytes(&reply, proto::Marshal(*response).first);
  }
  if (auto encryptErr = verifier->Encrypt(&reply, authentication::RequestID(request), 1)) {
    ESP_LOGE(TAG, "SELFTEST FAIL: the car could not encrypt: %s", encryptErr->String().c_str());
    return;
  }
  this->car_send_(reply);
}

}  // namespace esphome::tesla_ble_selftest
