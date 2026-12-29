// Runs the component's worker on a PC against the simulated car (lib/vehicle-command/test/upstream/car.go), which uses
// Tesla's own code for the car's side.

#include <atomic>
#include <thread>

#include <sys/wait.h>
#include <unistd.h>

#include "car_worker.h"
#include "passive_auth_proto.h"
#include "stream_proto.h"
#include "testing.h"
#include "verifier.h"

using namespace esphome::tesla_ble;
namespace go = ::tesla::go;

namespace {

constexpr auto ms = [](int n) { return go::milliseconds(n * (std::getenv("SLOW") ? 10 : 1)); };

struct Simulation : ::tesla::ble::Client, CarEvents {
  explicit Simulation(const char *car, bytes key = {}, go::Duration poll_timeout = ms(5000)) : worker("5YJ30123456789ABC", this, this) {
    int to[2], from[2];
    REQUIRE(pipe(to) == 0 && pipe(from) == 0);
    this->pid = fork();
    if (this->pid == 0) {
      dup2(to[0], 0);
      dup2(from[1], 1);
      for (int fd : {to[0], to[1], from[0], from[1]})
        close(fd);
      execl(car, car, nullptr);
      _exit(127);
    }
    close(to[0]);
    close(from[1]);
    this->to = to[1];
    this->from = from[0];
    this->notify = std::thread([this] {
      uint8_t buffer[200];
      for (ssize_t n; (n = ::read(this->from, buffer, sizeof(buffer))) > 0;) {
        std::lock_guard<std::mutex> lock(this->loop_mutex);
        if (this->up)
          this->worker.receive({buffer, size_t(n)});
      }
    });
    this->worker.stored_key = std::move(key);
    this->worker.poll_timeout = poll_timeout;
    for (const auto category : {StateCategory::Charge, StateCategory::Climate, StateCategory::SoftwareUpdate})
      this->worker.groups[size_t(category)].enabled = true;
    this->worker.offline_delay = ms(200);
    this->worker.connect_timeout = ms(1000);
    this->worker.retry_delay = ms(20);
    this->worker.answer_timeout = ms(200);
    this->worker.ready_timeout = ms(200);
    this->worker.unpaired_interval = ms(50);
    this->worker.body.interval = this->worker.body.charging_interval = ms(50);
    for (auto &group : this->worker.groups)
      group.interval = group.charging_interval = ms(50);
    auto &software_update = this->worker.groups[size_t(StateCategory::SoftwareUpdate)];
    software_update.interval = software_update.charging_interval = go::hours(1);
    software_update.fast = false;
    this->thread = std::thread([this] { this->worker.run(); });
  }
  ~Simulation() override {
    this->worker.stop();
    this->thread.join();
    close(this->to);
    int status;
    waitpid(this->pid, &status, 0);
    CHECK(status == 0);
    this->notify.join();
    close(this->from);
  }
  void link(bool up) {
    std::lock_guard<std::mutex> lock(this->loop_mutex);
    this->up = up;
    if (up) {
      this->worker.link_up(247);
    } else {
      this->worker.link_down();
    }
  }
  template<typename F> bool wait(F &&condition, go::Duration timeout = ms(5000)) {
    for (const auto start = go::Now(); go::Since(start) < timeout; std::this_thread::sleep_for(go::milliseconds(2))) {
      std::lock_guard<std::mutex> lock(this->mutex);
      if (condition())
        return true;
    }
    return false;
  }

  // BLE client
  error WriteCharacteristic(const Context &, ByteView data) override {
    if (!this->up)
      return ::tesla::protocol::ErrNotConnected;
    if (this->fail_write.exchange(false))
      return ::tesla::protocol::NewError("could not write to the car", false, true);
    if (this->deaf || (this->lose > 0 && --this->lose == 0))
      return nullptr;
    CHECK(::write(this->to, data.data(), data.size()) == ssize_t(data.size()));
    return nullptr;
  }
  void CancelConnection() override {
    this->cancels++;
    this->link(false);
  }

  // Events
  void on_car_connected(bool value) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->connected = value;
    this->connects += value;
  }
  void on_body_status(const BodyStatus *status) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->body = status == nullptr ? std::nullopt : std::optional(*status);
  }
  void on_vehicle_data(StateCategory category, std::shared_ptr<const VehicleData> value) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->software_updates += category == StateCategory::SoftwareUpdate && value != nullptr;
    this->data[category] = std::move(value);
  }
  void on_poll_success() override { this->polls++; }
  void on_poll_error(const std::string &message) override { this->on_command_error(message); }
  void on_command_error(const std::string &message) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->errors.push_back(message);
  }
  void on_new_key(const bytes &value) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->key = value;
  }
  void on_car_key(const bytes &) override {}

  CarWorker worker;
  std::mutex loop_mutex;  // the BLE events all come from one thread in ESPHome
  std::mutex mutex;
  std::atomic<bool> up{false}, deaf{false}, fail_write{false};
  std::atomic<int> lose{0};  // which of the next writes gets no answer
  std::atomic<int> cancels{0}, polls{0};
  bool connected{false};
  int connects{0};
  int software_updates{0};
  std::optional<BodyStatus> body;
  std::map<StateCategory, std::shared_ptr<const VehicleData>> data;
  std::vector<std::string> errors;
  bytes key;
  pid_t pid{-1};
  int to{-1}, from{-1};
  std::thread notify, thread;
};

/// A car in this process, with its own keys, for what the simulated car in Go doesn't do. Everything runs on the
/// worker's thread, except for what the test switches.
struct FakeCar : ::tesla::ble::Client, CarEvents {
  static constexpr char VIN[] = "5YJ30123456789ABC";

  using Message = ::tesla::universal::RoutableMessage;
  using Tamper = std::function<void(const Message &request, Message &reply)>;

  explicit FakeCar(const bytes &esp_key = {}, const bytes &known_car = {}, bool paired = true, Tamper tamper = {},
                   uint32_t saved_counter = 0)
      : tamper(std::move(tamper)), worker(VIN, this, this), paired(paired) {
    this->worker.stored_key = esp_key;
    this->worker.car_key = known_car;
    this->worker.legacy_counter = saved_counter;
    this->worker.offline_delay = ms(200);
    this->worker.retry_delay = this->worker.unpaired_interval = ms(20);
    this->worker.poll_timeout = ms(500);
    this->worker.answer_timeout = ms(100);
    this->worker.ready_timeout = ms(50);
    this->worker.result_timeout = ms(100);
    this->worker.body.interval = this->worker.body.charging_interval = ms(10);
    const auto poll = [this](StateCategory category, go::Duration interval) {
      this->worker.groups[size_t(category)] = {.interval = interval, .fast = false, .enabled = true, .last = {}};
    };
    poll(StateCategory::Charge, ms(40));
    poll(StateCategory::TirePressure, ms(40));
    poll(StateCategory::Media, ms(300));
    poll(StateCategory::Location, go::hours(1));
    for (const auto domain : {::tesla::protocol::DomainVCSEC, ::tesla::protocol::DomainInfotainment})
      this->keys[domain] = ::tesla::authentication::NewECDHPrivateKey().first;
    this->thread = std::thread([this] { this->worker.run(); });
    this->worker.link_up(247);
  }
  ~FakeCar() override {
    this->worker.stop();
    this->thread.join();
  }
  template<typename F> bool wait(F &&condition) {
    for (const auto start = go::Now(); go::Since(start) < ms(3000); std::this_thread::sleep_for(go::milliseconds(2))) {
      std::lock_guard<std::mutex> lock(this->mutex);
      if (condition())
        return true;
    }
    return false;
  }

  void answer(const bytes &data) {
    namespace universal = ::tesla::universal;
    namespace proto = ::tesla::proto;
    universal::RoutableMessage request, reply;
    CHECK_OK(proto::Unmarshal(data, &request));
    if (!request.has_to_destination) {
      this->handle_legacy_vcsec(data);
      return;
    }
    const auto domain = universal::ToDomain(request);
    const auto uuid = proto::GetBytes(request.uuid);
    universal::SetRoutingAddress(&reply.has_to_destination, &reply.to_destination,
                                 proto::GetBytes(request.from_destination.sub_destination.routing_address));
    universal::SetDomain(&reply.has_from_destination, &reply.from_destination, domain);
    proto::SetBytes(reply.request_uuid, uuid);
    auto &verifier = this->verifiers[domain];
    if (request.which_payload == UniversalMessage_RoutableMessage_session_info_request_tag) {
      const auto esp_key = proto::GetBytes(request.payload.session_info_request.public_key);
      verifier = ::tesla::authentication::NewVerifier(*this->keys[domain], ::tesla::AsBytes(VIN), domain,
                                                      esp_key).first;
      if (domain == ::tesla::protocol::DomainInfotainment) {
        std::lock_guard<std::mutex> lock(this->stream_mutex);
        this->stream_uuid.clear();
        this->stream_acked_mask = 0;
      }
      auto info = verifier->SessionInfo();
      if (!this->paired)  // authentic, but useless
        info.status = Signatures_Session_Info_Status_SESSION_INFO_STATUS_KEY_NOT_ON_WHITELIST;
      const bytes encoded = proto::Marshal(info).first;
      universal::SetProtobufMessageAsBytes(&reply, encoded);
      reply.which_payload = UniversalMessage_RoutableMessage_session_info_tag;
      proto::SetBytes(universal::NewSignatureData(&reply, Signatures_SignatureData_session_info_tag_tag)
                          ->sig_type.session_info_tag.tag,
                      verifier->session->SessionInfoHMAC(::tesla::AsBytes(VIN), uuid, encoded).first);
    } else if (universal::GetSignatureData(request) == nullptr) {
      proto::Message<PassiveAuth_UnsignedMessage> info_req;
      if (proto::Unmarshal(universal::GetProtobufMessageAsBytes(request), &info_req) == nullptr &&
          info_req.which_sub_message == PassiveAuth_UnsignedMessage_InformationRequest_tag &&
          info_req.sub_message.InformationRequest.informationRequestType ==
              PassiveAuth_InformationRequestType_INFORMATION_REQUEST_TYPE_GET_SESSION_DATA) {
        this->session_data_reads++;
        if (this->on_session_data)
          this->on_session_data();
        if (this->drop_session_data)
          return;
        proto::Message<PassiveAuth_FromVCSECMessage> info_reply;
        info_reply.which_sub_message = PassiveAuth_FromVCSECMessage_sessionInfo_tag;
        info_reply.sub_message.sessionInfo.counter = this->legacy_counter.load();
        universal::SetProtobufMessageAsBytes(&reply, proto::Marshal(info_reply).first);
      } else {
        ::tesla::vcsec::FromVCSECMessage status;
        status.which_sub_message = VCSEC_FromVCSECMessage_vehicleStatus_tag;
        status.sub_message.vehicleStatus.vehicleSleepStatus =
            this->asleep ? VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_ASLEEP
                         : VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
        status.sub_message.vehicleStatus.vehicleLockState =
            this->locked ? VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED
                         : VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_UNLOCKED;
        if (this->port_open) {
          status.sub_message.vehicleStatus.has_closureStatuses = true;
          status.sub_message.vehicleStatus.closureStatuses.chargePort = VCSEC_ClosureState_E_CLOSURESTATE_OPEN;
        }
        this->body_reads++;
        universal::SetProtobufMessageAsBytes(&reply, proto::Marshal(status).first);
      }
    } else if (!this->paired) {
      reply.has_signedMessageStatus = true;
      reply.signedMessageStatus.operation_status = UniversalMessage_OperationStatus_E_OPERATIONSTATUS_ERROR;
      reply.signedMessageStatus.signed_message_fault = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID;
    } else {
      auto [plaintext, err] = verifier->Verify(request);
      CHECK_OK(err);
      if (domain == ::tesla::protocol::DomainInfotainment) {
        if (this->ignore > 0) {
          this->ignore--;
          return;
        }
        if (this->handle_stream_action(request, plaintext, verifier.get()))
          return;
        ::tesla::carserver::Action action;
        CHECK_OK(proto::Unmarshal(plaintext, &action));
        if (this->mute && action.action_msg.vehicleAction.vehicle_action_msg.getVehicleData.has_getTirePressureState)
          return;
        this->infotainment_get_states++;
        auto response = std::make_unique<::tesla::carserver::Response>();
        response->has_actionStatus = true;
        if (action.action_msg.vehicleAction.vehicle_action_msg.getVehicleData.has_getChargeState) {
          if (this->charge_ok) {
            response->response_msg.vehicleData.has_charge_state = true;
            response->response_msg.vehicleData.charge_state.has_charging_state = true;
            response->response_msg.vehicleData.charge_state.charging_state.which_type =
                this->car_charging ? CarServer_ChargeState_ChargingState_Charging_tag
                                   : CarServer_ChargeState_ChargingState_Stopped_tag;
          } else {
            response->actionStatus.result = CarServer_OperationStatus_E_OPERATIONSTATUS_ERROR;  // it refuses this one
          }
        }
        if (action.action_msg.vehicleAction.vehicle_action_msg.getVehicleData.has_getClimateState &&
            this->car_climate_on) {
          response->response_msg.vehicleData.has_climate_state = true;
          response->response_msg.vehicleData.climate_state.which_optional_is_climate_on =
              CarServer_ClimateState_is_climate_on_tag;
          response->response_msg.vehicleData.climate_state.optional_is_climate_on.is_climate_on = true;
        }
        response->which_response_msg = CarServer_Response_vehicleData_tag;
        universal::SetProtobufMessageAsBytes(&reply, proto::Marshal(*response).first);
      } else {
        this->commands++;
        if (this->asleep.exchange(false))
          this->ignore = 2;  // infotainment starts later than the body
        universal::SetProtobufMessageAsBytes(&reply, bytes{0});
        reply.payload.protobuf_message_as_bytes->size = 0;
      }
      CHECK_OK(verifier->Encrypt(&reply, ::tesla::authentication::RequestID(request), 1));
    }
    if (this->tamper)
      this->tamper(request, reply);
    this->send_frame(reply);
  }

  void send_raw_frame(ByteView payload) {
    bytes out;
    out.reserve(2 + payload.size());
    out.push_back(uint8_t(payload.size() >> 8));
    out.push_back(uint8_t(payload.size()));
    out.insert(out.end(), payload.begin(), payload.end());
    this->worker.receive(out);
  }

  void send_frame(const ::tesla::universal::RoutableMessage &message) {
    this->send_raw_frame(::tesla::proto::Marshal(message).first);
  }

  void send_auth_request(ByteView token, PassiveAuth_AuthenticationLevel level, bool unwrapped) {
    namespace universal = ::tesla::universal;
    namespace proto = ::tesla::proto;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      this->active_auth_token.assign(token.begin(), token.end());
    }
    proto::Message<PassiveAuth_FromVCSECMessage> msg;
    msg.which_sub_message = PassiveAuth_FromVCSECMessage_authenticationRequest_tag;
    auto &req = msg.sub_message.authenticationRequest;
    req.has_sessionInfo = true;
    proto::SetBytes(req.sessionInfo.token, token);
    req.requestedLevel = level;
    const bytes encoded = proto::Marshal(msg).first;
    if (unwrapped) {
      this->send_raw_frame(encoded);
    } else {
      universal::RoutableMessage env;
      universal::SetDomain(&env.has_from_destination, &env.from_destination, ::tesla::protocol::DomainVCSEC);
      universal::SetDomain(&env.has_to_destination, &env.to_destination, UniversalMessage_Domain_DOMAIN_BROADCAST);
      universal::SetProtobufMessageAsBytes(&env, encoded);
      this->send_frame(env);
    }
  }

  void handle_legacy_vcsec(const bytes &data) {
    namespace proto = ::tesla::proto;
    proto::Message<PassiveAuth_ToVCSECMessage> env;
    if (proto::Unmarshal(data, &env) != nullptr || !env.has_signedMessage)
      return;
    const auto &sm = env.signedMessage;
    if (sm.signatureType != PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM &&
        sm.signatureType != PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN)
      return;  // e.g. PRESENT_KEY pairing request
    auto it = this->verifiers.find(::tesla::protocol::DomainVCSEC);
    if (it == this->verifiers.end() || it->second == nullptr)
      return;
    const auto send_status = [&](uint32_t op_status, uint32_t counter, uint32_t info) {
      proto::Message<PassiveAuth_FromVCSECMessage> reply;
      reply.which_sub_message = PassiveAuth_FromVCSECMessage_commandStatus_tag;
      reply.sub_message.commandStatus.operationStatus = op_status;
      reply.sub_message.commandStatus.has_signedMessageStatus = true;
      reply.sub_message.commandStatus.signedMessageStatus.counter = counter;
      reply.sub_message.commandStatus.signedMessageStatus.signedMessageInformation = info;
      this->send_raw_frame(proto::Marshal(reply).first);
    };
    if (sm.counter <= this->legacy_counter.load()) {
      send_status(VCSEC_OperationStatus_E_OPERATIONSTATUS_ERROR, sm.counter, passive_auth::kFaultIvSmallerThanExpected);
      return;
    }
    const std::array<uint8_t, 4> iv = {
        uint8_t((sm.counter >> 24) & 0xFF),
        uint8_t((sm.counter >> 16) & 0xFF),
        uint8_t((sm.counter >> 8) & 0xFF),
        uint8_t(sm.counter & 0xFF),
    };
    bytes aad;
    if (sm.signatureType == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN) {
      std::lock_guard<std::mutex> lock(this->mutex);
      aad = this->active_auth_token;
    }
    auto [pt, err] = it->second->session->Decrypt(iv, proto::GetBytes(sm.protobufMessageAsBytes), aad,
                                                  proto::GetBytes(sm.signature));
    CHECK_OK(err);
    proto::Message<PassiveAuth_UnsignedMessage> umsg;
    CHECK_OK(proto::Unmarshal(pt, &umsg));
    CHECK(umsg.which_sub_message == PassiveAuth_UnsignedMessage_authenticationResponse_tag);
    this->legacy_counter = sm.counter;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      this->passive_responses.push_back({sm.counter, sm.signatureType,
                                         umsg.sub_message.authenticationResponse.authenticationLevel,
                                         umsg.sub_message.authenticationResponse.authenticationRejection});
    }
    send_status(VCSEC_OperationStatus_E_OPERATIONSTATUS_OK, sm.counter, 0);
  }

  void send_vcsec_broadcast(const BodyStatus &status) {
    namespace universal = ::tesla::universal;
    ::tesla::vcsec::FromVCSECMessage from_vcsec;
    from_vcsec.which_sub_message = VCSEC_FromVCSECMessage_vehicleStatus_tag;
    from_vcsec.sub_message.vehicleStatus = status;
    universal::RoutableMessage msg;
    universal::SetDomain(&msg.has_from_destination, &msg.from_destination, ::tesla::protocol::DomainVCSEC);
    universal::SetDomain(&msg.has_to_destination, &msg.to_destination, UniversalMessage_Domain_DOMAIN_BROADCAST);
    universal::SetProtobufMessageAsBytes(&msg, ::tesla::proto::Marshal(from_vcsec).first);
    this->send_frame(msg);
  }

  static uint32_t sub_mask_from(const Stream_VehicleDataSubscription &sub) {
    uint32_t mask = 0;
    if (sub.charge_state_max_update_rate_ms > 0) mask |= stream_proto::category_bit(StateCategory::Charge);
    if (sub.climate_state_max_update_rate_ms > 0) mask |= stream_proto::category_bit(StateCategory::Climate);
    if (sub.drive_state_max_update_rate_ms > 0) mask |= stream_proto::category_bit(StateCategory::Drive);
    if (sub.location_state_max_update_rate_ms > 0) mask |= stream_proto::category_bit(StateCategory::Location);
    if (sub.closures_state_max_update_rate_ms > 0) mask |= stream_proto::category_bit(StateCategory::Closures);
    if (sub.charge_schedule_state_max_update_rate_ms > 0)
      mask |= stream_proto::category_bit(StateCategory::ChargeSchedule);
    if (sub.preconditioning_schedule_state_max_update_rate_ms > 0)
      mask |= stream_proto::category_bit(StateCategory::PreconditioningSchedule);
    return mask;
  }

  static uint32_t ack_mask_from(const Stream_VehicleDataAck &ack) {
    uint32_t mask = 0;
    if (ack.has_charge_state) mask |= stream_proto::category_bit(StateCategory::Charge);
    if (ack.has_climate_state) mask |= stream_proto::category_bit(StateCategory::Climate);
    if (ack.has_closures_state) mask |= stream_proto::category_bit(StateCategory::Closures);
    if (ack.has_drive_state) mask |= stream_proto::category_bit(StateCategory::Drive);
    if (ack.has_location_state) mask |= stream_proto::category_bit(StateCategory::Location);
    if (ack.has_charge_schedule_state) mask |= stream_proto::category_bit(StateCategory::ChargeSchedule);
    if (ack.has_preconditioning_schedule_state)
      mask |= stream_proto::category_bit(StateCategory::PreconditioningSchedule);
    return mask;
  }

  void send_stream_encrypted(ByteView plaintext) {
    namespace universal = ::tesla::universal;
    namespace proto = ::tesla::proto;
    std::lock_guard<std::mutex> lock(this->stream_mutex);
    if (this->stream_uuid.empty())
      return;
    auto it = this->verifiers.find(::tesla::protocol::DomainInfotainment);
    if (it == this->verifiers.end() || it->second == nullptr)
      return;
    universal::RoutableMessage msg;
    universal::SetRoutingAddress(&msg.has_to_destination, &msg.to_destination, this->stream_addr);
    universal::SetDomain(&msg.has_from_destination, &msg.from_destination, ::tesla::protocol::DomainInfotainment);
    proto::SetBytes(msg.request_uuid, this->stream_uuid);
    universal::SetProtobufMessageAsBytes(&msg, plaintext);
    CHECK_OK(it->second->Encrypt(&msg, this->stream_request_id, ++this->stream_counter));
    this->send_frame(msg);
  }

  void push_stream_vehicle_data(uint32_t group_mask) {
    auto response = std::make_unique<::tesla::carserver::Response>();
    response->which_response_msg = CarServer_Response_vehicleData_tag;
    auto &vd = response->response_msg.vehicleData;
    const google_protobuf_Timestamp ts{1700000000 + int64_t(++this->stream_ts), 0};
    if (group_mask & stream_proto::category_bit(StateCategory::Charge)) {
      vd.has_charge_state = true;
      vd.charge_state.has_timestamp = true;
      vd.charge_state.timestamp = ts;
      vd.charge_state.has_charging_state = true;
      vd.charge_state.charging_state.which_type = this->car_charging
                                                      ? CarServer_ChargeState_ChargingState_Charging_tag
                                                      : CarServer_ChargeState_ChargingState_Stopped_tag;
      vd.charge_state.which_optional_battery_level = CarServer_ChargeState_battery_level_tag;
      vd.charge_state.optional_battery_level.battery_level = 82;
    }
    if (group_mask & stream_proto::category_bit(StateCategory::Climate)) {
      vd.has_climate_state = true;
      vd.climate_state.has_timestamp = true;
      vd.climate_state.timestamp = ts;
      vd.climate_state.which_optional_is_climate_on = CarServer_ClimateState_is_climate_on_tag;
      vd.climate_state.optional_is_climate_on.is_climate_on = this->car_climate_on.load();
    }
    if (group_mask & stream_proto::category_bit(StateCategory::Closures)) {
      vd.has_closures_state = true;
      vd.closures_state.has_timestamp = true;
      vd.closures_state.timestamp = ts;
    }
    if (group_mask & stream_proto::category_bit(StateCategory::Drive)) {
      vd.has_drive_state = true;
      vd.drive_state.has_timestamp = true;
      vd.drive_state.timestamp = ts;
    }
    this->send_stream_encrypted(::tesla::proto::Marshal(*response).first);
  }

  void push_stream_ping(int32_t ping_id = 0) {
    auto response = std::make_unique<::tesla::carserver::Response>();
    response->which_response_msg = CarServer_Response_ping_tag;
    response->response_msg.ping.ping_id = ping_id;
    this->send_stream_encrypted(::tesla::proto::Marshal(*response).first);
  }

  bool handle_stream_action(const ::tesla::universal::RoutableMessage &request, ByteView plaintext,
                            ::tesla::authentication::Verifier *verifier) {
    namespace universal = ::tesla::universal;
    namespace proto = ::tesla::proto;
    proto::Message<Stream_Action> action;
    if (proto::Unmarshal(plaintext, &action) != nullptr || !action.has_vehicleAction)
      return false;
    const auto &va = action.vehicleAction;
    if (va.which_vehicle_action_msg == Stream_VehicleAction_vehicleDataSubscription_tag) {
      const uint32_t mask = sub_mask_from(va.vehicle_action_msg.vehicleDataSubscription);
      {
        std::lock_guard<std::mutex> lock(this->mutex);
        this->sub_masks.push_back(mask);
      }
      const auto addr = proto::GetBytes(request.from_destination.sub_destination.routing_address);
      const auto uuid = proto::GetBytes(request.uuid);
      if (this->on_subscribe && this->on_subscribe())
        return true;
      if (this->reject_stream) {
        proto::Message<Stream_Response> resp;
        resp.has_vehicle_data_subscription_response = true;
        proto::SetString(resp.vehicle_data_subscription_response.error, "not supported");
        universal::RoutableMessage reply;
        universal::SetRoutingAddress(&reply.has_to_destination, &reply.to_destination, addr);
        universal::SetDomain(&reply.has_from_destination, &reply.from_destination,
                             ::tesla::protocol::DomainInfotainment);
        proto::SetBytes(reply.request_uuid, uuid);
        universal::SetProtobufMessageAsBytes(&reply, proto::Marshal(resp).first);
        CHECK_OK(verifier->Encrypt(&reply, ::tesla::authentication::RequestID(request), 1));
        this->send_frame(reply);
        return true;
      }
      uint32_t unacked = 0;
      {
        std::lock_guard<std::mutex> lock(this->stream_mutex);
        this->stream_addr.assign(addr.begin(), addr.end());
        this->stream_uuid.assign(uuid.begin(), uuid.end());
        this->stream_request_id = ::tesla::authentication::RequestID(request);
        this->stream_counter = 0;
        unacked = mask & ~this->stream_acked_mask;
      }
      // Handshake: actionStatus = OK (0a00) + empty VehicleDataSubscriptionResponse (3200)
      this->send_stream_encrypted(bytes{0x0a, 0x00});
      this->send_stream_encrypted(bytes{0x32, 0x00});
      if (unacked != 0 && !this->suppress_initial_push)
        this->push_stream_vehicle_data(unacked);
      return true;
    }
    if (va.which_vehicle_action_msg == Stream_VehicleAction_vehicleDataAck_tag) {
      const uint32_t acked = ack_mask_from(va.vehicle_action_msg.vehicleDataAck);
      {
        std::lock_guard<std::mutex> lock(this->stream_mutex);
        this->stream_acked_mask |= acked;
        this->last_ack_mask = acked;
      }
      this->stream_acks++;
      const auto now = go::Now();
      if (this->last_ack.has_value())
        this->longest_ack_gap = std::max(this->longest_ack_gap.load(), now - *this->last_ack);
      this->last_ack = now;
      return true;
    }
    if (va.which_vehicle_action_msg == Stream_VehicleAction_cancelVehicleDataSubscription_tag) {
      {
        std::lock_guard<std::mutex> lock(this->stream_mutex);
        this->stream_uuid.clear();
        this->stream_acked_mask = 0;
      }
      this->stream_cancels++;
      universal::RoutableMessage reply;
      universal::SetRoutingAddress(&reply.has_to_destination, &reply.to_destination,
                                   proto::GetBytes(request.from_destination.sub_destination.routing_address));
      universal::SetDomain(&reply.has_from_destination, &reply.from_destination, ::tesla::protocol::DomainInfotainment);
      proto::SetBytes(reply.request_uuid, proto::GetBytes(request.uuid));
      universal::SetProtobufMessageAsBytes(&reply, bytes{0x0a, 0x00});
      CHECK_OK(verifier->Encrypt(&reply, ::tesla::authentication::RequestID(request), 1));
      this->send_frame(reply);
      return true;
    }
    return false;
  }

  error WriteCharacteristic(const Context &, ByteView data) override {
    this->incoming.insert(this->incoming.end(), data.begin(), data.end());
    if (this->incoming.size() < 2 || this->incoming.size() < 2u + (this->incoming[0] << 8 | this->incoming[1]))
      return nullptr;
    const bytes message(this->incoming.begin() + 2, this->incoming.end());
    this->incoming.clear();
    if (this->fail_legacy_writes > 0) {
      ::tesla::proto::Message<PassiveAuth_ToVCSECMessage> env;
      if (::tesla::proto::Unmarshal(message, &env) == nullptr && env.has_signedMessage &&
          (env.signedMessage.signatureType == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM ||
           env.signedMessage.signatureType == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN)) {
        this->fail_legacy_writes--;
        return ::tesla::errors::New("simulated write error");
      }
    }
    if (!this->deaf)
      this->answer(message);
    return nullptr;
  }
  void CancelConnection() override { this->worker.link_down(); }

  // Events
  void on_car_connected(bool value) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->connected = value;
    this->connects += value;
  }
  void on_body_status(const BodyStatus *status) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->body = status == nullptr ? std::nullopt : std::optional(*status);
  }
  void on_vehicle_data(StateCategory category, std::shared_ptr<const VehicleData> value) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->reads[category] += value != nullptr;
    if (value != nullptr)
      this->order.push_back(category);
    this->data[category] = std::move(value);
  }
  void on_poll_success() override { this->polls++; }
  void on_poll_error(const std::string &message) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->poll_error = message;
  }
  void on_command_error(const std::string &message) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->command_errors.push_back(message);
  }
  void on_new_key(const bytes &value) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->esp_key = value;
  }
  void on_car_key(const bytes &value) override {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->car_key = value;
    this->car_keys++;
  }
  void on_legacy_counter(uint32_t counter) override { this->saved_legacy_counter = counter; }

  const Tamper tamper;
  CarWorker worker;
  std::map<::tesla::universal::Domain, std::shared_ptr<::tesla::authentication::NativeECDHKey>> keys;
  std::map<::tesla::universal::Domain, std::unique_ptr<::tesla::authentication::Verifier>> verifiers;
  bytes incoming;
  std::mutex mutex, stream_mutex;
  std::atomic<bool> paired, deaf{false}, asleep{false}, locked{false}, port_open{false};
  std::atomic<bool> charge_ok{false}, car_charging{false}, car_climate_on{false};
  std::function<bool()> on_subscribe;  // returns true to leave the request without an answer
  std::optional<go::Time> last_ack;    // worker's thread only
  std::atomic<go::Duration> longest_ack_gap{go::Duration::zero()};
  std::atomic<bool> reject_stream{false}, suppress_initial_push{false};
  std::atomic<bool> mute{false};  // no answer when asked for the tire pressure
  std::atomic<int> ignore{0};  // how many of the next requests to infotainment get no answer
  struct PassiveRecord {
    uint32_t counter;
    PassiveAuth_SignatureType sig_type;
    PassiveAuth_AuthenticationLevel level;
    PassiveAuth_AuthenticationRejection rejection;
  };
  std::atomic<bool> drop_session_data{false};
  std::function<void()> on_session_data;
  std::atomic<int> fail_legacy_writes{0};
  std::atomic<uint32_t> saved_legacy_counter{0};
  std::atomic<int> polls{0}, commands{0}, body_reads{0}, infotainment_get_states{0}, session_data_reads{0};
  std::atomic<int> stream_acks{0}, stream_cancels{0}, stream_ts{0};
  std::atomic<uint32_t> last_ack_mask{0}, legacy_counter{0};
  bytes active_auth_token;
  std::vector<PassiveRecord> passive_responses;
  bool connected{false};
  int connects{0}, car_keys{0};
  std::optional<BodyStatus> body;
  std::vector<uint32_t> sub_masks;
  bytes stream_addr, stream_uuid, stream_request_id;
  uint32_t stream_counter{0}, stream_acked_mask{0};
  std::map<StateCategory, std::shared_ptr<const VehicleData>> data;
  std::map<StateCategory, int> reads;
  std::vector<StateCategory> order;
  std::string poll_error;
  std::vector<std::string> command_errors;
  bytes esp_key, car_key;
  std::thread thread;
};

const auto LOCK = [](Vehicle &v, const Context &ctx) { return v.Lock(ctx); };

/// Runs a command and returns its result, or nullopt if it never ran.
std::optional<std::string> run(Simulation &s, Target target, error (*command)(Vehicle &, const Context &)) {
  auto result = std::make_shared<std::optional<std::string>>();
  CHECK(s.worker.send({"test", target, [&s, result, command](Vehicle &v, const Context &ctx) {
                         error err = command(v, ctx);
                         std::lock_guard<std::mutex> lock(s.mutex);
                         *result = ::tesla::testing::Describe(err);
                         return err;
                       }}));
  s.wait([&] { return result->has_value(); });
  std::lock_guard<std::mutex> lock(s.mutex);
  return *result;
}

const char *car() { return std::getenv("CAR"); }  // main() checks that it is set

}  // namespace

TEST(PollGroup) {
  const auto s = [](int n) { return go::Duration(go::seconds(n)); };
  const go::Time now = go::Time{} + go::hours(1);
  PollGroup group;
  CHECK(group.due(false, false) == go::Time{});  // never read, so now
  group.last = now;
  CHECK(group.due(false, false) == now + s(90) && group.due(true, false) == now + s(20));
  CHECK(group.due(false, true) == now + s(1) && group.due(true, true) == now + s(1));
  group.fast = false;
  CHECK(group.due(false, true) == now + s(90));
  group.fast = true;
  group.interval = go::milliseconds(500);
  CHECK(group.due(false, true) == now + go::milliseconds(500));  // fast polling never slows a group down
}

TEST(WorkerPollsGroupsOnTheirOwn) {
  FakeCar car;
  // The body every 10 ms, tire pressure every 40 ms, media every 300 ms, location once
  REQUIRE(car.wait([&] { return car.reads[StateCategory::Media] == 3; }));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.reads[StateCategory::TirePressure] > 6);
  CHECK(car.polls > 2 * car.reads[StateCategory::TirePressure]);  // the body also on its own
  CHECK(car.reads[StateCategory::Location] == 1);
  CHECK(car.reads.count(StateCategory::Climate) == 0);  // not enabled
}

TEST(WorkerReadsEveryGroupAgain) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.reads[StateCategory::Location] == 1; }));
  car.worker.link_down();
  REQUIRE(car.wait([&] { return !car.connected && car.data[StateCategory::Location] == nullptr; }));
  car.worker.link_up(247);  // after the car was away, even what isn't due has to be read
  CHECK(car.wait([&] { return car.reads[StateCategory::Location] == 2; }));
}

TEST(WorkerPollsAndRunsCommands) {
  Simulation s(car());
  CHECK(!s.wait([&] { return s.connected; }, ms(50)));
  s.link(true);
  REQUIRE(s.wait([&] { return s.data[StateCategory::Charge] != nullptr && s.data[StateCategory::Climate] != nullptr; }));
  CHECK(s.connected && s.connects == 1 && s.key.size() == 32);
  CHECK(s.body.has_value() && s.body->vehicleLockState == VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED);
  CHECK(s.data[StateCategory::Charge]->charge_state.optional_battery_level.battery_level == 77);

  // The simulated car restarts during one of these, so that includes a resync
  for (int i = 0; i < 5; i++) {
    CHECK(run(s, Target::BODY, [](Vehicle &v, const Context &ctx) { return v.Unlock(ctx); }) == "nil");
    CHECK(run(s, Target::INFOTAINMENT, [](Vehicle &v, const Context &ctx) { return v.HonkHorn(ctx); }) == "nil");
  }
  CHECK(s.errors.empty());
  CHECK(run(s, Target::INFOTAINMENT, [](Vehicle &v, const Context &ctx) { return v.SetVehicleName(ctx, "Čuk"); }) ==
        "car could not execute command: no Čuk");
  CHECK(s.wait([&] { return s.errors.size() == 1; }));
  CHECK(s.errors[0] == "test: car could not execute command: no Čuk");
  const int polls = s.polls;
  CHECK(s.wait([&] { return s.polls > polls + 2; }));
  CHECK(s.wait([&] { return s.software_updates == 1; }));  // not on every poll
}

TEST(WorkerWakesTheCar) {
  Simulation s(car());
  s.link(true);
  // Software updates are read last, and a command can cut a poll short
  REQUIRE(s.wait([&] { return s.software_updates == 1; }));
  // The simulated car falls asleep on this command, and doesn't answer for infotainment until it is woken up
  CHECK(run(s, Target::BODY, [](Vehicle &v, const Context &ctx) { return v.AutoSecureVehicle(ctx); }) == "nil");
  CHECK(s.wait([&] {
    return s.body.has_value() &&
           s.body->vehicleSleepStatus == VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_ASLEEP;
  }));
  // The values stay, but polling must not ask for new ones, because that would wake it
  const auto asleep = s.data[StateCategory::Charge];
  const int polls = s.polls;
  CHECK(s.wait([&] { return s.polls > polls + 3; }));
  CHECK(s.connected && asleep != nullptr && s.data[StateCategory::Charge] == asleep);
  CHECK(run(s, Target::INFOTAINMENT, [](Vehicle &v, const Context &ctx) { return v.HonkHorn(ctx); }) == "nil");
  CHECK(s.wait([&] { return s.data[StateCategory::Charge] != asleep; }));
  CHECK(s.wait([&] { return s.software_updates == 2; }));  // again after waking up
  CHECK(s.errors.empty());
}

TEST(WorkerForgetsWhileAsleep) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.data[StateCategory::Location] != nullptr; }));
  car.worker.unknown_while_asleep = true;
  car.asleep = true;
  CHECK(car.wait([&] {
    return car.data[StateCategory::TirePressure] == nullptr && car.data[StateCategory::Location] == nullptr;
  }));
  CHECK(car.connected);
  car.asleep = false;
  CHECK(car.wait([&] { return car.data[StateCategory::Location] != nullptr; }));
}

TEST(WorkerSurvivesLinkLoss) {
  Simulation s(car());
  s.link(true);
  REQUIRE(s.wait([&] { return s.data[StateCategory::Charge] != nullptr; }));

  // A short interruption isn't reported, and a command waits for it to end
  s.link(false);
  std::thread reconnect([&] {
    std::this_thread::sleep_for(ms(50));
    s.link(true);
  });
  CHECK(run(s, Target::BODY, LOCK) == "nil");
  reconnect.join();
  CHECK(s.connected && s.connects == 1 && s.errors.empty());

  // A long one is: everything becomes unknown, and commands fail right away
  s.link(false);
  CHECK(s.wait([&] {
    return !s.connected && !s.body.has_value() && s.data[StateCategory::Charge] == nullptr &&
           s.data[StateCategory::Climate] == nullptr;
  }));
  CHECK(s.worker.send({"Lock", Target::BODY, LOCK}));
  CHECK(s.wait([&] { return !s.errors.empty(); }));
  CHECK(s.errors.size() == 1 && s.errors[0] == "Lock: the car is not in range");
  s.link(true);
  CHECK(s.wait([&] { return s.connected && s.connects == 2 && s.data[StateCategory::Charge] != nullptr; }));
}

TEST(WorkerRestartsDeadLink) {
  Simulation s(car(), {}, ms(60));
  s.link(true);
  REQUIRE(s.wait([&] { return s.connected; }));
  s.deaf = true;
  CHECK(s.wait([&] { return s.cancels == 1; }));
  CHECK(s.wait([&] { return !s.connected; }));
  CHECK(s.errors.size() >= 3 && s.errors[0] == "Poll: the car did not answer in time");
  s.deaf = false;
  s.link(true);
  CHECK(s.wait([&] { return s.connected; }));
}

TEST(WorkerWaitsLongerAfterABeacon) {
  Simulation s(car());
  s.link(true);
  REQUIRE(s.wait([&] { return s.connected; }));
  const auto reconnect_slowly = [&] {
    return std::thread([&] {
      std::this_thread::sleep_for(ms(400));
      s.link(true);
    });
  };

  // The car is still there, so it isn't offline
  s.link(false);
  s.worker.beacon();
  std::thread first = reconnect_slowly();
  CHECK(run(s, Target::BODY, LOCK) == "nil");
  first.join();
  CHECK(s.connects == 1 && s.errors.empty());

  // It comes back after it was offline, and a command waits for the link
  s.link(false);
  REQUIRE(s.wait([&] { return !s.connected; }));
  s.worker.beacon();
  std::this_thread::sleep_for(ms(20));
  std::thread second = reconnect_slowly();
  CHECK(run(s, Target::BODY, LOCK) == "nil");
  second.join();
  CHECK(s.errors.empty());

  // There are beacons, but it never connects
  s.link(false);
  s.worker.beacon();
  CHECK(s.wait([&] { return !s.connected; }));
  s.worker.beacon();
  std::this_thread::sleep_for(ms(20));
  CHECK(s.worker.send({"Lock", Target::BODY, LOCK}));
  CHECK(s.wait([&] { return s.errors.size() == 1 && s.errors[0] == "Lock: the car is not in range"; }));
}

TEST(WorkerNoticesAFlappingLink) {
  Simulation s(car());
  s.link(true);
  REQUIRE(s.wait([&] { return s.connected; }));
  s.deaf = true;  // no link lasts long enough for an answer, and no interruption is long enough to count as offline
  for (int i = 0; i < 12; i++) {
    s.link(false);
    s.worker.beacon();
    std::this_thread::sleep_for(ms(50));
    s.link(true);
    std::this_thread::sleep_for(ms(50));
  }
  CHECK(!s.connected && s.data[StateCategory::Charge] == nullptr);
  s.deaf = false;
  CHECK(s.wait([&] { return s.connected; }));
}

TEST(WorkerRetriesCommands) {
  Simulation s(car());
  s.link(true);
  REQUIRE(s.wait([&] { return s.software_updates == 1; }));
  const auto honk = [](Vehicle &v, const Context &ctx) { return v.HonkHorn(ctx); };

  // The link drops while it still checks whether the car is awake
  s.deaf = true;
  std::thread reconnect([&] {
    std::this_thread::sleep_for(ms(50));
    s.link(false);
    s.deaf = false;
    std::this_thread::sleep_for(ms(50));
    s.link(true);
  });
  CHECK(run(s, Target::INFOTAINMENT, honk) == "nil");
  reconnect.join();

  // The car sleeps, and the request to wake up gets lost
  CHECK(s.worker.send({"Sleep", Target::BODY, [&](Vehicle &v, const Context &ctx) {
                         error err = v.AutoSecureVehicle(ctx);
                         s.lose = 2;  // after the check whether it is awake
                         return err;
                       }}));
  CHECK(run(s, Target::INFOTAINMENT, honk) == "nil");
  CHECK(s.lose == 0);

  // A write fails
  CHECK(s.worker.send({"Lock", Target::BODY, [&](Vehicle &v, const Context &ctx) {
                         s.fail_write = true;
                         return v.Lock(ctx);
                       }}));
  CHECK(run(s, Target::BODY, LOCK) == "nil");
  CHECK(!s.fail_write && s.errors.empty());
}

TEST(WorkerDoesNotRepeatCommands) {
  Simulation s(car());
  s.link(true);
  REQUIRE(s.wait([&] { return s.connected; }));
  std::atomic<int> runs{0};
  CHECK(s.worker.send({"Next track", Target::BODY, [&](Vehicle &v, const Context &ctx) {
                         runs++;
                         s.deaf = true;  // the car may have got it, but the answer never comes
                         return v.Lock(ctx);
                       }}));
  REQUIRE(s.wait([&] { return s.deaf.load(); }));
  std::this_thread::sleep_for(ms(20));
  s.link(false);
  s.deaf = false;
  s.link(true);
  CHECK(s.wait([&] { return !s.errors.empty(); }));
  const int polls = s.polls;
  CHECK(s.wait([&] { return s.polls > polls + 1; }));
  CHECK(runs == 1 && s.errors.size() == 1 && s.errors[0] == "Next track: the connection to the car was lost");
}

TEST(WorkerPairs) {
  setenv("UNPAIRED", "1", 1);
  Simulation s(car());
  unsetenv("UNPAIRED");
  s.link(true);
  CHECK(s.wait([&] { return !s.errors.empty(); }));
  CHECK(!s.connected && s.errors[0].find("not been paired") != std::string::npos);
  CHECK(s.cancels == 0);
  CHECK(s.worker.pair());
  CHECK(s.wait([&] { return s.connected; }));  // the simulated car accepts the key without a card
}

TEST(WorkerKeepsTheKey) {
  Simulation first(car());
  first.link(true);
  REQUIRE(first.wait([&] { return first.key.size() == 32 && first.connected; }));
  Simulation second(car(), first.key);
  second.link(true);
  CHECK(second.wait([&] { return second.connected; }));
  CHECK(second.key.empty());
}

// A new key would have to be paired again, so a damaged one must not be replaced silently.
TEST(WorkerReportsADamagedKey) {
  FakeCar car(bytes(32, 0xFF));
  CHECK(car.wait([&] { return car.poll_error.find("invalid private key") != std::string::npos; }));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.esp_key.empty() && car.connects == 0);
}

TEST(WorkerQueueIsLimited) {
  Simulation s(car());
  int accepted = 0;
  for (int i = 0; i < 20; i++)
    accepted += s.worker.send({"Lock", Target::BODY, LOCK});
  CHECK(accepted == 12);
  CHECK(s.wait([&] { return s.errors.size() == 12; }));  // none are lost without a word
}

TEST(WorkerTrustsOnlyThePairedCar) {
  bytes esp_key, car_key;
  {
    FakeCar car;
    REQUIRE(car.wait([&] { return car.connected && car.car_key.size() == 65; }));
    esp_key = car.esp_key;
    car_key = car.car_key;
  }
  // It advertises the same name and starts a session, but with its own keys
  FakeCar impostor(esp_key, car_key);
  CHECK(impostor.wait([&] { return impostor.poll_error.find("not the car that was paired") != std::string::npos; }));
  CHECK(impostor.connects == 0 && impostor.car_keys == 0 && impostor.commands == 0);
}

TEST(WorkerTrustsANewCarAfterPairing) {
  const auto other = ::tesla::authentication::NewECDHPrivateKey().first;
  const auto view = other->PublicBytes();
  FakeCar car({}, {view.begin(), view.end()});
  // The link has to survive the refusals, because Pair needs it
  REQUIRE(car.wait([&] { return !car.poll_error.empty(); }));
  std::this_thread::sleep_for(ms(300));
  CHECK(!car.connected && car.car_keys == 0);
  CHECK(car.worker.pair());
  CHECK(car.wait([&] { return car.connected && car.car_keys == 1; }));
}

TEST(WorkerReadsWhatACommandChangedFirst) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.reads[StateCategory::Location] == 1 && car.reads[StateCategory::Media] > 0; }));
  const auto change = [&](StateCategory group) {
    CHECK(car.worker.send({"Change", Target::BODY,
                           [&](Vehicle &, const Context &) -> error {
                             std::this_thread::sleep_for(ms(60));  // so that the tire pressure is due as well
                             std::lock_guard<std::mutex> lock(car.mutex);
                             car.order.clear();
                             return nullptr;
                           },
                           group}));
  };
  change(StateCategory::Media);  // comes after the tire pressure otherwise
  CHECK(car.wait([&] {
    return car.order.size() > 1 && car.order[0] == StateCategory::Media && car.order[1] == StateCategory::TirePressure;
  }));
  change(StateCategory::Location);  // isn't due for an hour, and doesn't take part in fast polling
  CHECK(car.wait([&] { return car.reads[StateCategory::Location] == 2; }));
  CHECK(car.wait([&] { return car.order.size() > 3; }));
  CHECK(car.order[0] == StateCategory::Location && car.reads[StateCategory::Location] == 2);  // only once
}

// An unpaired key still gets authentic session info, which must not count as a connection
TEST(WorkerNeedsAPairedKey) {
  FakeCar car({}, {}, false);
  REQUIRE(car.wait([&] { return !car.poll_error.empty(); }));
  std::this_thread::sleep_for(ms(300));
  CHECK(!car.connected && car.connects == 0 && car.car_keys == 0);
  car.paired = true;
  CHECK(car.wait([&] { return car.connected; }));
  // The key is removed on the car's screen
  car.paired = false;
  CHECK(car.wait([&] { return !car.connected; }));
  std::this_thread::sleep_for(ms(300));
  CHECK(!car.connected && car.connects == 1);
}

TEST(WorkerSkipsRefusedData) {
  FakeCar car;
  CHECK(car.wait([&] { return car.polls > 2 && car.data[StateCategory::TirePressure] != nullptr; }));
  CHECK(car.data[StateCategory::Charge] == nullptr && car.poll_error.empty());
}

// A real car ignores about one in 500
TEST(WorkerRepeatsUnansweredReads) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.polls > 2; }));
  for (int i = 0; i < 3; i++) {
    car.ignore = 1;
    CHECK(car.wait([&] { return car.ignore == 0; }));
    const int polls = car.polls;
    CHECK(car.wait([&] { return car.polls > polls + 1; }));
  }
  CHECK(car.poll_error.empty() && car.connects == 1);
}

TEST(WorkerWaitsForInfotainment) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.polls > 2; }));
  car.asleep = true;
  const int polls = car.polls;
  REQUIRE(car.wait([&] { return car.polls > polls + 2; }));
  std::atomic<int> tries{0}, done{0};
  CHECK(car.worker.send({"Honk", Target::INFOTAINMENT, [&](Vehicle &v, const Context &ctx) {
                           tries++;
                           const error err = v.HonkHorn(ctx);
                           done += err == nullptr;
                           return err;
                         }}));
  CHECK(car.wait([&] { return done == 1; }));
  CHECK(tries == 1 && !car.asleep && car.command_errors.empty() && car.poll_error.empty());
}

TEST(WorkerRunsWhatWaitsBehindAnUnansweredCommand) {
  FakeCar car;
  car.worker.command_timeout = ms(400);
  REQUIRE(car.wait([&] { return car.polls > 2; }));
  CHECK(car.worker.send({"Honk", Target::INFOTAINMENT, [&](Vehicle &v, const Context &ctx) {
                           car.ignore = 1;
                           return v.HonkHorn(ctx);
                         }}));
  CHECK(car.worker.send({"Lock", Target::BODY, LOCK}));
  CHECK(car.wait([&] { return car.commands == 1 && car.command_errors.size() == 1; }));
  CHECK(car.command_errors[0] == "Honk: the car did not answer in time");
}

TEST(WorkerDropsLateCommands) {
  FakeCar car;
  car.worker.command_timeout = ms(300);
  car.worker.result_timeout = ms(200);
  REQUIRE(car.wait([&] { return car.connected; }));
  car.deaf = true;
  for (int i = 0; i < 3; i++)
    CHECK(car.worker.send({"Lock", Target::BODY, LOCK}));
  CHECK(car.wait([&] { return car.command_errors.size() == 3; }));
  CHECK(car.command_errors[2] == "Lock: the car did not answer in time");
  car.deaf = false;
  const int polls = car.polls;
  CHECK(car.wait([&] { return car.polls > polls + 1; }));
  CHECK(car.commands == 0);
}

TEST(WorkerReadsTheOthersIfOneGroupIsMute) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.reads[StateCategory::Media] > 0 && car.data[StateCategory::TirePressure] != nullptr; }));
  car.mute = true;
  CHECK(car.wait([&] { return car.data[StateCategory::TirePressure] == nullptr; }));
  std::unique_lock<std::mutex> lock(car.mutex);
  const int media = car.reads[StateCategory::Media];  // comes after the tire pressure
  lock.unlock();
  CHECK(car.wait([&] { return car.reads[StateCategory::Media] > media + 2; }));
  CHECK(car.connected && car.poll_error.empty());
  car.mute = false;
  CHECK(car.wait([&] { return car.data[StateCategory::TirePressure] != nullptr; }));
}

TEST(WorkerRunsACommandThatComesWithTheLink) {
  FakeCar car;
  for (int i = 0; i < 10; i++) {
    REQUIRE(car.wait([&] { return car.connected; }));
    car.worker.link_down();
    REQUIRE(car.wait([&] { return !car.connected; }));
    std::this_thread::sleep_for(ms(5));
    car.worker.link_up(247);
    CHECK(car.worker.send({"Lock", Target::BODY, LOCK}));
    CHECK(car.wait([&] { return car.commands == i + 1; }));
  }
  CHECK(car.command_errors.empty());
}

// The car slept and woke up while it was away, so what was known about infotainment doesn't count anymore
TEST(WorkerWaitsForInfotainmentAfterTheCarWasAway) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.polls > 2; }));
  car.worker.link_down();
  REQUIRE(car.wait([&] { return !car.connected; }));
  car.ignore = 2;
  std::atomic<int> tries{0}, done{0};
  car.worker.beacon();
  std::this_thread::sleep_for(ms(10));
  CHECK(car.worker.send({"Honk", Target::INFOTAINMENT, [&](Vehicle &v, const Context &ctx) {
                           tries++;
                           const error err = v.HonkHorn(ctx);
                           done += err == nullptr;
                           return err;
                         }}));
  std::this_thread::sleep_for(ms(10));
  car.worker.link_up(247);
  CHECK(car.wait([&] { return done == 1; }));
  CHECK(tries == 1 && car.command_errors.empty());
}

// Someone who recorded the paired car's handshake can repeat it, but only with the UUID from back then
TEST(WorkerIgnoresARecordedHandshake) {
  namespace proto = ::tesla::proto;
  const auto is_handshake = [](const FakeCar::Message &request) {
    return request.which_payload == UniversalMessage_RoutableMessage_session_info_request_tag &&
           ::tesla::universal::ToDomain(request) == ::tesla::protocol::DomainVCSEC;
  };
  bytes esp_key, car_key, recorded;
  {
    FakeCar car({}, {}, true, [&](const FakeCar::Message &request, FakeCar::Message &reply) {
      if (is_handshake(request))
        recorded = proto::Marshal(reply).first;
    });
    REQUIRE(car.wait([&] { return car.connected && car.car_key.size() == 65; }));
    esp_key = car.esp_key;
    car_key = car.car_key;
    car.worker.stop();
    car.thread.join();
    car.thread = std::thread([] {});
  }
  std::atomic<int> replays{0};
  FakeCar impostor(esp_key, car_key, true, [&](const FakeCar::Message &request, FakeCar::Message &reply) {
    if (!is_handshake(request))
      return;
    const auto address = proto::GetBytes(reply.to_destination.sub_destination.routing_address);
    const bytes to(address.begin(), address.end());
    CHECK_OK(proto::Unmarshal(recorded, &reply));
    proto::SetBytes(reply.to_destination.sub_destination.routing_address, to);
    replays++;
  });
  CHECK(impostor.wait([&] { return replays > 2; }));
  CHECK(!impostor.connected && impostor.connects == 0);
}

// Anyone nearby can send one, so it must not count as done
TEST(WorkerIgnoresAnUnencryptedReplyToACommand) {
  namespace universal = ::tesla::universal;
  FakeCar car({}, {}, true, [](const FakeCar::Message &request, FakeCar::Message &reply) {
    if (universal::ToDomain(request) != ::tesla::protocol::DomainVCSEC || universal::GetSignatureData(request) == nullptr)
      return;
    universal::ClearSignatureData(&reply);
    universal::SetProtobufMessageAsBytes(&reply, bytes{});
  });
  REQUIRE(car.wait([&] { return car.connected; }));
  CHECK(car.worker.send({"Lock", Target::BODY, LOCK}));
  CHECK(car.wait([&] { return car.command_errors.size() == 1; }));
  CHECK(car.commands == 1 && car.command_errors[0] == "Lock: the car did not answer in time");
}

TEST(WorkerBroadcastTriggersAuthenticatedPoll) {
  FakeCar car;
  car.worker.broadcast_cooldown = ms(20);
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  std::this_thread::sleep_for(ms(30));

  // Unchanged broadcast is ignored
  const int before = car.body_reads;
  BodyStatus same{};
  same.vehicleSleepStatus = VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
  same.vehicleLockState = VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_UNLOCKED;
  car.send_vcsec_broadcast(same);
  std::this_thread::sleep_for(ms(40));
  CHECK(car.body_reads == before);

  // Changed broadcast triggers an authenticated poll without trusting the broadcast payload directly
  BodyStatus changed = same;
  changed.vehicleLockState = VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED;
  car.send_vcsec_broadcast(changed);
  CHECK(car.wait([&] { return car.body_reads > before; }));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    CHECK(car.body->vehicleLockState == VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_UNLOCKED);
  }

  // When the authenticated state also matches the change, the updated state is published
  std::this_thread::sleep_for(ms(30));
  car.locked = true;
  const int before2 = car.body_reads;
  car.send_vcsec_broadcast(changed);
  CHECK(car.wait([&] { return car.body_reads > before2 && car.body->vehicleLockState == VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED; }));
}

TEST(WorkerBroadcastDoesNotWakeSleepingCar) {
  FakeCar car;
  car.asleep = true;
  car.worker.broadcast_cooldown = ms(20);
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = go::hours(1);
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  std::this_thread::sleep_for(ms(30));

  const int before = car.body_reads;
  BodyStatus status{};
  status.vehicleSleepStatus = VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_ASLEEP;
  status.vehicleLockState = VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED;
  car.locked = true;
  car.send_vcsec_broadcast(status);
  CHECK(car.wait([&] { return car.body_reads > before && car.body->vehicleLockState == VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED; }));
  CHECK(car.asleep.load());
  CHECK(car.commands == 0);
  CHECK(car.reads.empty());
}

TEST(StreamRatesDependOnTheGroup) {
  using stream_proto::category_bit;
  ::tesla::proto::Message<Stream_Action> action;
  const uint32_t mask = category_bit(StateCategory::Charge) | category_bit(StateCategory::Climate);
  REQUIRE(::tesla::proto::Unmarshal(stream_proto::encode_vehicle_data_subscription(600, 30, mask), &action) == nullptr);
  const auto &sub = action.vehicleAction.vehicle_action_msg.vehicleDataSubscription;
  CHECK(sub.charge_state_max_update_rate_ms == 1000);
  CHECK(sub.climate_state_max_update_rate_ms == 2000);
  CHECK(sub.drive_state_max_update_rate_ms == 0);  // not subscribed
}

TEST(WorkerStagedStreamSubscribesWithoutMtuOverflow) {
  FakeCar car;
  car.charge_ok = true;
  car.car_charging = true;
  car.worker.streaming = true;
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = ms(200);
  car.worker.stream_keepalive_interval = ms(500);
  car.worker.stream_renew_after = go::hours(1);
  car.worker.stream_silence_timeout = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  for (const auto cat : {StateCategory::Charge, StateCategory::Climate, StateCategory::Closures, StateCategory::Drive})
    car.worker.groups[size_t(cat)] = {
        .interval = go::hours(1), .charging_interval = go::hours(1), .fast = true, .enabled = true, .last = {}};
  car.worker.groups[size_t(StateCategory::TirePressure)] = {
      .interval = ms(40), .charging_interval = ms(40), .fast = false, .enabled = true, .last = {}};

  const uint32_t b_charge = stream_proto::category_bit(StateCategory::Charge);
  const uint32_t b_climate = stream_proto::category_bit(StateCategory::Climate);
  const uint32_t b_closures = stream_proto::category_bit(StateCategory::Closures);
  const uint32_t b_drive = stream_proto::category_bit(StateCategory::Drive);
  const std::vector<uint32_t> expected = {
      b_charge,
      b_charge | b_climate,
      b_charge | b_climate | b_closures,
      b_charge | b_climate | b_closures | b_drive,
  };
  CHECK(car.wait([&] { return car.sub_masks.size() >= 4 && car.stream_acks >= 4; }));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    CHECK(car.sub_masks == expected);
    CHECK(car.data[StateCategory::Charge] != nullptr &&
          car.data[StateCategory::Charge]->charge_state.optional_battery_level.battery_level == 82);
  }
  CHECK(car.stream_cancels == 0);

  // Streamed groups suppress GetState polling while non-streamable TirePressure still polls
  const int tp_before = [&] {
    std::lock_guard<std::mutex> lock(car.mutex);
    return car.reads[StateCategory::TirePressure];
  }();
  const int charge_before = [&] {
    std::lock_guard<std::mutex> lock(car.mutex);
    return car.reads[StateCategory::Charge];
  }();
  CHECK(car.wait([&] { return car.reads[StateCategory::TirePressure] >= tp_before + 2; }));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    CHECK(car.reads[StateCategory::Charge] == charge_before);
  }

  // Incremental push updates the entity and sends an ACK
  const int acks_before = car.stream_acks;
  car.push_stream_vehicle_data(b_charge);
  CHECK(car.wait([&] { return car.reads[StateCategory::Charge] == charge_before + 1 && car.stream_acks > acks_before; }));
}

TEST(WorkerStreamKeepaliveRenewalAndSilenceRecovery) {
  FakeCar car;
  car.charge_ok = true;
  car.car_climate_on = true;
  car.worker.streaming = true;
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = ms(300);
  car.worker.stream_keepalive_interval = ms(40);
  car.worker.stream_renew_after = ms(160);
  car.worker.stream_silence_timeout = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  car.worker.groups[size_t(StateCategory::Climate)] = {
      .interval = go::hours(1), .charging_interval = go::hours(1), .fast = false, .enabled = true, .last = {}};

  // Initial subscribe + periodic 4s keepalives + in-place renewal without Cancel
  CHECK(car.wait([&] { return car.sub_masks.size() >= 2 && car.stream_acks >= 4; }));
  CHECK(car.stream_cancels == 0);

  // Response.ping triggers an immediate VehicleDataAck
  const int acks_before = car.stream_acks;
  car.push_stream_ping(1);
  CHECK(car.wait([&] { return car.stream_acks > acks_before; }));

  // Silence timeout restarts staged subscription cleanly
  car.worker.stream_renew_after = go::hours(1);
  car.worker.stream_silence_timeout = ms(80);
  const size_t subs_before = [&] {
    std::lock_guard<std::mutex> lock(car.mutex);
    return car.sub_masks.size();
  }();
  CHECK(car.wait([&] { return car.sub_masks.size() > subs_before; }));
}

TEST(WorkerStreamCancelsWhenIdleForSleep) {
  FakeCar car;
  car.asleep = true;
  car.charge_ok = true;
  car.car_charging = false;
  car.car_climate_on = false;
  car.worker.streaming = true;
  car.worker.fast_time = ms(40);
  car.worker.stream_change_duration = ms(160);
  car.worker.body.interval = car.worker.body.charging_interval = go::hours(1);
  car.worker.stream_keepalive_interval = ms(40);
  car.worker.stream_renew_after = go::hours(1);
  car.worker.stream_silence_timeout = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  car.worker.groups[size_t(StateCategory::Climate)] = {
      .interval = go::hours(1), .charging_interval = go::hours(1), .fast = false, .enabled = true, .last = {}};

  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  CHECK(car.sub_masks.empty());
  car.asleep = false;
  BodyStatus awake{};
  awake.vehicleSleepStatus = VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
  car.send_vcsec_broadcast(awake);

  // Streams past fast_poll_time for stream_change_duration after waking, then cancels automatically when idle
  CHECK(car.wait([&] { return car.sub_masks.size() == 1 && car.stream_acks >= 1; }));
  std::this_thread::sleep_for(ms(70));
  CHECK(car.stream_cancels == 0);
  CHECK(car.wait([&] { return car.stream_cancels == 1; }));

  // Keepalive stops completely after cancel and does not restart fast polling
  const int acks_after = car.stream_acks;
  const int bodies_after = car.body_reads;
  std::this_thread::sleep_for(ms(120));
  CHECK(car.stream_acks == acks_after);
  CHECK(car.body_reads == bodies_after);
}

TEST(WorkerStreamResubscribesAfterReconnect) {
  FakeCar car;
  car.charge_ok = true;
  car.car_charging = true;
  car.worker.streaming = true;
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = ms(200);
  car.worker.stream_keepalive_interval = ms(500);
  car.worker.stream_renew_after = go::hours(1);
  car.worker.stream_silence_timeout = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  car.worker.groups[size_t(StateCategory::Charge)] = {
      .interval = go::hours(1), .charging_interval = go::hours(1), .fast = false, .enabled = true, .last = {}};

  REQUIRE(car.wait([&] { return car.sub_masks.size() == 1 && car.stream_acks >= 1; }));
  car.worker.link_down();
  std::this_thread::sleep_for(ms(30));
  car.worker.link_up(247);
  CHECK(car.wait([&] { return car.sub_masks.size() >= 2 && car.stream_acks >= 2; }));
}

TEST(WorkerStreamRejectionFallsBackToPolling) {
  FakeCar car;
  car.charge_ok = true;
  car.car_charging = true;
  car.reject_stream = true;
  car.worker.streaming = true;
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = ms(30);
  car.worker.stream_retry_delay = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  car.worker.groups[size_t(StateCategory::Charge)] = {
      .interval = ms(30), .charging_interval = ms(30), .fast = false, .enabled = true, .last = {}};

  CHECK(car.wait([&] { return car.sub_masks.size() == 1; }));
  const int gets_before = car.infotainment_get_states;
  CHECK(car.wait([&] { return car.infotainment_get_states >= gets_before + 2; }));
  CHECK(car.poll_error.empty());
}

namespace {

BodyStatus awake_status(bool locked) {
  BodyStatus status{};
  status.vehicleSleepStatus = VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
  status.vehicleLockState = locked ? VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED
                                   : VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_UNLOCKED;
  return status;
}

/// Streams one group, and does nothing else unless a test asks for it.
void stream_only(FakeCar &car, StateCategory category, go::Duration interval = go::hours(1)) {
  car.charge_ok = true;
  car.worker.streaming = true;
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = go::hours(1);
  car.worker.stream_keepalive_interval = ms(40);
  car.worker.stream_renew_after = go::hours(1);
  car.worker.stream_silence_timeout = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  car.worker.groups[size_t(category)] = {
      .interval = interval, .charging_interval = interval, .fast = false, .enabled = true, .last = {}};
}

}  // namespace

TEST(WorkerBroadcastDuringTheCooldownIsNotLost) {
  FakeCar car;
  car.worker.broadcast_cooldown = ms(100);
  car.worker.fast_time = ms(1);
  car.worker.body.interval = car.worker.body.charging_interval = go::hours(1);
  for (auto &group : car.worker.groups)
    group.enabled = false;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  std::this_thread::sleep_for(ms(30));

  const auto shows = [&](VCSEC_VehicleLockState_E state) {
    return car.wait([&] { return car.body->vehicleLockState == state; });
  };
  car.locked = true;
  car.send_vcsec_broadcast(awake_status(true));
  REQUIRE(shows(VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED));
  const int before = car.body_reads;
  car.locked = false;
  car.send_vcsec_broadcast(awake_status(false));
  std::this_thread::sleep_for(ms(40));
  CHECK(car.body_reads == before);  // it waits
  CHECK(shows(VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_UNLOCKED));
}

TEST(WorkerBroadcastWaitsForTheRetryDelay) {
  std::atomic<int> handshakes{0};
  FakeCar car({}, {}, false, [&](const FakeCar::Message &request, FakeCar::Message &) {
    handshakes += request.which_payload == UniversalMessage_RoutableMessage_session_info_request_tag;
  });
  car.worker.unpaired_interval = car.worker.body.interval = go::hours(1);
  car.worker.body.fast = false;
  car.worker.broadcast_cooldown = ms(10);
  std::this_thread::sleep_for(ms(200));
  const int before = handshakes;
  CHECK(before > 0);
  for (int i = 0; i < 5; i++) {
    car.send_vcsec_broadcast(awake_status(false));
    std::this_thread::sleep_for(ms(20));
  }
  CHECK(handshakes == before);
}

TEST(WorkerStreamSurvivesABroadcastDuringACommand) {
  FakeCar *self = nullptr;
  std::atomic<bool> armed{false};
  FakeCar car({}, {}, true, [&](const FakeCar::Message &request, FakeCar::Message &) {
    if (::tesla::universal::ToDomain(request) != ::tesla::protocol::DomainVCSEC ||
        ::tesla::universal::GetSignatureData(request) == nullptr || !armed.exchange(false))
      return;
    self->locked = true;
    self->send_vcsec_broadcast(awake_status(true));  // before the answer to the command
  });
  self = &car;
  car.car_charging = true;
  stream_only(car, StateCategory::Charge);
  REQUIRE(car.wait([&] { return car.stream_acks >= 2; }));

  armed = true;
  CHECK(car.worker.send({"Lock", Target::BODY, LOCK}));
  CHECK(car.wait([&] { return car.body->vehicleLockState == VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED; }));
  std::this_thread::sleep_for(ms(50));
  CHECK(car.stream_cancels == 0);
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.sub_masks.size() == 1);
}

TEST(WorkerStreamResumesRightAfterACommandInterruptsIt) {
  FakeCar car;
  car.car_charging = true;
  stream_only(car, StateCategory::Charge);
  car.worker.stream_retry_delay = go::hours(1);
  std::atomic<bool> first{true};
  car.on_subscribe = [&] {
    if (!first.exchange(false))
      return false;
    car.worker.send({"Lock", Target::BODY, LOCK});
    return true;
  };
  CHECK(car.wait([&] { return car.stream_acks >= 1; }));
  CHECK(car.commands == 1 && car.stream_cancels == 0);
}

// The car ends a stream after 5 s without an ack, and an unanswered read takes longer than that
TEST(WorkerStreamIsKeptAliveDuringASlowRead) {
  FakeCar car;
  car.car_charging = true;
  car.mute = true;
  stream_only(car, StateCategory::Charge);
  REQUIRE(car.wait([&] { return car.stream_acks >= 1; }));
  car.worker.groups[size_t(StateCategory::TirePressure)] = {
      .interval = ms(100), .charging_interval = ms(100), .fast = false, .enabled = true, .last = {}};
  car.send_vcsec_broadcast(awake_status(true));  // to notice the new group
  std::this_thread::sleep_for(ms(600));
  CHECK(car.stream_acks >= 10);
  CHECK(car.longest_ack_gap.load() < ms(80));  // of 40
}

// Pings keep coming while the pushes are too large to arrive
TEST(WorkerStreamReadsAGroupThatIsNotPushed) {
  FakeCar car;
  car.car_charging = true;
  stream_only(car, StateCategory::Charge, ms(60));
  REQUIRE(car.wait([&] { return car.stream_acks >= 1; }));
  const auto reads = [&] {
    std::lock_guard<std::mutex> lock(car.mutex);
    return car.reads[StateCategory::Charge];
  };
  const int before = reads(), gets = car.infotainment_get_states;
  for (int i = 0; i < 40; i++) {
    car.push_stream_ping(i);
    std::this_thread::sleep_for(ms(10));
  }
  CHECK(reads() >= before + 3);
  CHECK(car.infotainment_get_states >= gets + 3 && car.stream_cancels == 0);
}

TEST(WorkerStreamReadsAGroupThatWasNeverPushed) {
  FakeCar car;
  car.car_charging = true;
  car.suppress_initial_push = true;
  stream_only(car, StateCategory::Charge, ms(20));
  REQUIRE(car.wait([&] { return car.sub_masks.size() == 1; }));
  const int gets = car.infotainment_get_states;
  CHECK(car.wait([&] { return car.infotainment_get_states >= gets + 5; }));
}

TEST(WorkerStreamsForAWhileAfterTheBodyChanges) {
  FakeCar car;
  stream_only(car, StateCategory::Climate);
  car.worker.stream_change_duration = ms(150);
  car.worker.broadcast_cooldown = ms(1);
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  std::this_thread::sleep_for(ms(50));
  const auto cancels = [&] { return car.wait([&] { return car.stream_cancels == int(car.sub_masks.size()); }); };
  REQUIRE(cancels());  // of the short one after it connected, if any
  size_t subs = car.sub_masks.size();

  // The charge port stays open, but only opening it counts
  car.port_open = true;
  auto status = awake_status(false);
  status.has_closureStatuses = true;
  status.closureStatuses.chargePort = VCSEC_ClosureState_E_CLOSURESTATE_OPEN;
  car.send_vcsec_broadcast(status);
  CHECK(car.wait([&] { return car.sub_masks.size() == subs + 1; }));
  std::this_thread::sleep_for(ms(70));
  CHECK(car.stream_cancels == int(subs));
  CHECK(cancels());
  std::this_thread::sleep_for(ms(100));
  CHECK(car.sub_masks.size() == subs + 1);

  // Locks count too
  car.locked = true;
  status.vehicleLockState = VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED;
  car.send_vcsec_broadcast(status);
  CHECK(car.wait([&] { return car.sub_masks.size() == subs + 2; }));
  CHECK(cancels());

  // And what changed while the link was lost
  car.worker.link_down();
  REQUIRE(car.wait([&] { return !car.connected; }));
  car.locked = false;
  car.worker.link_up(247);
  CHECK(car.wait([&] { return car.sub_masks.size() == subs + 3; }));
  std::this_thread::sleep_for(ms(70));
  CHECK(car.stream_cancels == int(subs + 2));
  CHECK(cancels());
}

TEST(WorkerStreamDoesNotRestartForAnIdleCarAfterReconnect) {
  FakeCar car;
  car.asleep = true;
  stream_only(car, StateCategory::Climate);
  car.worker.fast_time = {};  // it streams during that too
  car.worker.stream_change_duration = ms(100);
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  car.asleep = false;
  car.send_vcsec_broadcast(awake_status(false));
  REQUIRE(car.wait([&] { return car.stream_cancels == 1; }));

  car.worker.link_down();
  REQUIRE(car.wait([&] { return !car.connected; }));
  car.worker.link_up(247);
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  std::this_thread::sleep_for(ms(100));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.sub_masks.size() == 1);
}

// Otherwise the retry delay of the old subscription would hold back the new one, in a busy loop
TEST(WorkerStreamRenewsAfterAnErrorOnTheOldSubscription) {
  namespace universal = ::tesla::universal;
  FakeCar car;
  car.car_charging = true;
  stream_only(car, StateCategory::Charge);
  car.worker.stream_retry_delay = go::hours(1);
  car.worker.stream_renew_after = ms(100);
  std::atomic<int> subscribes{0};
  car.on_subscribe = [&] {
    if (++subscribes != 2)
      return false;
    car.worker.stream_renew_after = go::hours(1);
    universal::RoutableMessage fault;
    universal::SetRoutingAddress(&fault.has_to_destination, &fault.to_destination, car.stream_addr);
    universal::SetDomain(&fault.has_from_destination, &fault.from_destination, ::tesla::protocol::DomainInfotainment);
    ::tesla::proto::SetBytes(fault.request_uuid, car.stream_uuid);
    fault.has_signedMessageStatus = true;
    fault.signedMessageStatus.operation_status = UniversalMessage_OperationStatus_E_OPERATIONSTATUS_ERROR;
    fault.signedMessageStatus.signed_message_fault = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INTERNAL;
    car.send_frame(fault);
    return false;
  };
  CHECK(car.wait([&] { return subscribes == 3; }));  // it starts again right away
  std::this_thread::sleep_for(ms(50));
  CHECK(subscribes == 3);
}

TEST(WorkerStreamReadsAfterACommandDespiteAnOlderPush) {
  FakeCar *self = nullptr;
  std::atomic<bool> armed{false};
  FakeCar car({}, {}, true, [&](const FakeCar::Message &request, FakeCar::Message &) {
    if (::tesla::universal::ToDomain(request) != ::tesla::protocol::DomainVCSEC ||
        ::tesla::universal::GetSignatureData(request) == nullptr || !armed.exchange(false))
      return;
    self->push_stream_vehicle_data(stream_proto::category_bit(StateCategory::Charge));  // still charging
    self->car_charging = false;
  });
  self = &car;
  car.car_charging = true;
  stream_only(car, StateCategory::Charge);
  REQUIRE(car.wait([&] { return car.stream_acks >= 1; }));
  armed = true;
  CHECK(car.worker.send({"Stop charging", Target::BODY, LOCK, StateCategory::Charge}));
  CHECK(car.wait([&] {
    return car.data[StateCategory::Charge]->charge_state.charging_state.which_type ==
           CarServer_ChargeState_ChargingState_Stopped_tag;
  }));
}

TEST(WorkerStreamAcknowledgesSeveralPushesAtOnce) {
  FakeCar car;
  car.car_charging = true;
  stream_only(car, StateCategory::Charge);
  car.worker.groups[size_t(StateCategory::Climate)] = car.worker.groups[size_t(StateCategory::Charge)];
  car.worker.stream_keepalive_interval = go::hours(1);
  car.worker.stream_renew_after = ms(200);
  const uint32_t charge = stream_proto::category_bit(StateCategory::Charge);
  const uint32_t climate = stream_proto::category_bit(StateCategory::Climate);
  std::atomic<int> subscribes{0}, acks{0};
  car.on_subscribe = [&] {
    if (++subscribes == 3) {  // the first two added the groups
      car.worker.stream_renew_after = go::hours(1);
      acks = car.stream_acks.load();
      car.push_stream_vehicle_data(charge);
      car.push_stream_vehicle_data(climate);
    }
    return false;
  };
  CHECK(car.wait([&] { return subscribes == 3 && car.stream_acks > acks; }));
  std::this_thread::sleep_for(ms(50));
  CHECK(car.stream_acks == acks + 1);
  CHECK(car.last_ack_mask == (charge | climate));
}

TEST(WorkerStreamKeepsAPushThatArrivesDuringRenewal) {
  FakeCar car;
  car.car_charging = true;
  stream_only(car, StateCategory::Charge);
  car.worker.stream_keepalive_interval = go::hours(1);  // the timer would pick it up too
  car.worker.stream_renew_after = ms(100);
  std::atomic<int> subscribes{0};
  car.on_subscribe = [&] {
    if (++subscribes == 2) {
      car.worker.stream_renew_after = go::hours(1);
      car.car_charging = false;
      car.push_stream_vehicle_data(stream_proto::category_bit(StateCategory::Charge));
    }
    return false;
  };
  CHECK(car.wait([&] {
    const auto &charge = car.data[StateCategory::Charge];
    return charge != nullptr &&
           charge->charge_state.charging_state.which_type == CarServer_ChargeState_ChargingState_Stopped_tag;
  }));
}

TEST(WorkerPassiveEntryOffIgnoresChallenges) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  const bytes token(20, 0x42);
  car.send_auth_request(token, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, true);
  car.send_auth_request(token, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  std::this_thread::sleep_for(ms(80));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.passive_responses.empty());
  CHECK(car.session_data_reads == 0);
}

TEST(WorkerPassiveEntryAnswersUnwrappedAndWrappedChallenges) {
  FakeCar car;
  car.legacy_counter = 10;
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  // Initial toggle-on prompt may have already synced counter and sent NONE; now test unwrapped + wrapped challenges.
  REQUIRE(car.wait([&] { return car.session_data_reads >= 1; }));
  const size_t base = [&] {
    std::lock_guard<std::mutex> lock(car.mutex);
    return car.passive_responses.size();
  }();
  const uint32_t counter_before = car.legacy_counter.load();

  const bytes tok1(20, 0x11);
  car.send_auth_request(tok1, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, true);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == base + 1; }));
  // Repeating the same token must not produce a duplicate reply.
  car.send_auth_request(tok1, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  std::this_thread::sleep_for(ms(60));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    CHECK(car.passive_responses.size() == base + 1);
    const auto &r = car.passive_responses.back();
    CHECK(r.counter == counter_before + 1);
    CHECK(r.sig_type == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN);
    CHECK(r.level == PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE);
    CHECK(r.rejection == PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_NONE);
  }

  const bytes tok2(20, 0x22);
  car.send_auth_request(tok2, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_UNLOCK, false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == base + 2; }));
  std::lock_guard<std::mutex> lock(car.mutex);
  const auto &r2 = car.passive_responses.back();
  CHECK(r2.counter == counter_before + 2);
  CHECK(r2.level == PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_UNLOCK);
}

TEST(WorkerPassiveEntryDoesNotAnswerUnverifiedCar) {
  bytes esp_key, car_key;
  {
    FakeCar car;
    REQUIRE(car.wait([&] { return car.connected && car.car_key.size() == 65; }));
    esp_key = car.esp_key;
    car_key = car.car_key;
  }
  FakeCar impostor(esp_key, car_key);
  impostor.worker.set_passive_entry(true);
  REQUIRE(impostor.wait([&] { return impostor.poll_error.find("not the car that was paired") != std::string::npos; }));
  impostor.send_auth_request(bytes(20, 0xAA), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, true);
  std::this_thread::sleep_for(ms(80));
  std::lock_guard<std::mutex> lock(impostor.mutex);
  CHECK(impostor.passive_responses.empty());
}

TEST(WorkerPassiveEntryToggleOnPromptsAndToggleOffRevokes) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  // Toggling ON while connected without a fresh token prompts VCSEC with NONE (AES_GCM).
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 1; }));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    const auto &r = car.passive_responses[0];
    CHECK(r.sig_type == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM);
    CHECK(r.level == PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE);
  }
  // Toggling OFF after passive use immediately prompts VCSEC with NONE so we can revoke with PASSIVE_DISABLED.
  car.worker.set_passive_entry(false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 2; }));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    const auto &r2 = car.passive_responses[1];
    CHECK(r2.sig_type == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM);
    CHECK(r2.level == PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE);
    CHECK(r2.rejection == PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_NONE);
  }
  car.send_auth_request(bytes(20, 0x33), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 3; }));
  std::lock_guard<std::mutex> lock(car.mutex);
  const auto &r3 = car.passive_responses[2];
  CHECK(r3.sig_type == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN);
  CHECK(r3.level == PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE);
  CHECK(r3.rejection == PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_PASSIVE_DISABLED);
}

TEST(WorkerPassiveEntryToggleOffDuringSyncDoesNotSendDrive) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  car.on_session_data = [&] { car.worker.set_passive_entry(false); };
  car.send_auth_request(bytes(20, 0x44), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.session_data_reads == 1; }));
  std::this_thread::sleep_for(ms(80));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.passive_responses.empty());
}

TEST(WorkerPassiveEntryResyncsCounterAfterIvFault) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 1; }));
  // Advance the car's counter ahead so the first attempt hits FAULT_IV_SMALLER_THAN_EXPECTED.
  // The worker must resync via GET_SESSION_DATA and retry the same challenge once, succeeding with counter 51.
  const int syncs_before = car.session_data_reads.load();
  car.legacy_counter = 50;
  car.send_auth_request(bytes(20, 0x55), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 2; }));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    CHECK(car.session_data_reads > syncs_before);
    CHECK(car.passive_responses.back().counter == 51);
    CHECK(car.passive_responses.back().level == PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE);
  }
  // Switched OFF with the counter behind again: must also resync and send PASSIVE_DISABLED.
  car.worker.set_passive_entry(false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 3; }));  // immediate NONE prompt
  const int syncs_off = car.session_data_reads.load();
  car.legacy_counter = 90;
  car.send_auth_request(bytes(20, 0x66), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 4; }));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.session_data_reads > syncs_off);
  CHECK(car.passive_responses.back().counter == 91);
  CHECK(car.passive_responses.back().rejection ==
        PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_PASSIVE_DISABLED);
}

TEST(WorkerPassiveEntryAnswersDuringSlowPollAndCommand) {
  FakeCar car;
  car.worker.answer_timeout = ms(400);
  car.worker.poll_timeout = ms(2000);
  car.worker.result_timeout = ms(800);
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.connected && car.session_data_reads >= 1; }));
  const size_t base = [&] {
    std::lock_guard<std::mutex> lock(car.mutex);
    return car.passive_responses.size();
  }();

  // Stall polling on TirePressure (no reply for 2 * 400 ms) and send a challenge mid-poll.
  car.mute = true;
  std::this_thread::sleep_for(ms(60));
  const auto poll_t0 = go::Now();
  car.send_auth_request(bytes(20, 0x71), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == base + 1; }));
  CHECK(go::Since(poll_t0) < ms(250));
  car.mute = false;

  // Stall an infotainment command (ignore replies) and send a challenge mid-command.
  car.ignore = 5;
  CHECK(car.worker.send({"SlowHonk", Target::INFOTAINMENT,
                         [](Vehicle &v, const Context &ctx) { return v.HonkHorn(ctx); }}));
  std::this_thread::sleep_for(ms(40));
  const auto cmd_t0 = go::Now();
  car.send_auth_request(bytes(20, 0x72), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == base + 2; }));
  CHECK(go::Since(cmd_t0) < ms(250));
  car.ignore = 0;
}

TEST(WorkerPassiveEntryIgnoresUntrustedCountersAndRefusesWrap) {
  namespace proto = ::tesla::proto;
  FakeCar car({}, {}, false);  // start unpaired so verified_ is false
  REQUIRE(car.wait([&] { return !car.poll_error.empty(); }));
  // Inject unsolicited SessionInfo and CommandStatus with 0xFFFFFFFE before verification.
  proto::Message<PassiveAuth_FromVCSECMessage> spoof_si;
  spoof_si.which_sub_message = PassiveAuth_FromVCSECMessage_sessionInfo_tag;
  spoof_si.sub_message.sessionInfo.counter = 0xFFFFFFFEu;
  car.send_raw_frame(proto::Marshal(spoof_si).first);
  proto::Message<PassiveAuth_FromVCSECMessage> spoof_cs;
  spoof_cs.which_sub_message = PassiveAuth_FromVCSECMessage_commandStatus_tag;
  spoof_cs.sub_message.commandStatus.operationStatus = VCSEC_OperationStatus_E_OPERATIONSTATUS_OK;
  spoof_cs.sub_message.commandStatus.has_signedMessageStatus = true;
  spoof_cs.sub_message.commandStatus.signedMessageStatus.counter = 0xFFFFFFFEu;
  car.send_raw_frame(proto::Marshal(spoof_cs).first);
  std::this_thread::sleep_for(ms(50));

  // Now pair and verify; counter must start from the car's true value (0 -> 1), not 0xFFFFFFFF.
  car.paired = true;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 1; }));
  CHECK(car.passive_responses[0].counter == 1);

  // If the car reports UINT32_MAX, the worker must refuse to send rather than wrap to 0.
  car.worker.link_down();
  REQUIRE(car.wait([&] { return !car.connected; }));
  car.legacy_counter = std::numeric_limits<uint32_t>::max();
  car.worker.link_up(247);
  REQUIRE(car.wait([&] { return car.connected && car.session_data_reads >= 2; }));
  car.send_auth_request(bytes(20, 0x81), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  std::this_thread::sleep_for(ms(80));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.passive_responses.size() == 1);
}

TEST(WorkerPassiveEntryNeverReusesIvAfterFailedSyncOrReboot) {
  bytes esp_key, car_key;
  uint32_t saved_ctr = 0;
  {
    FakeCar car;
    car.drop_session_data = true;
    REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
    car.worker.set_passive_entry(true);
    car.send_auth_request(bytes(20, 0x91), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
    REQUIRE(car.wait([&] { return car.session_data_reads >= 2; }));
    std::this_thread::sleep_for(ms(40));
    // Must not send with counter 1 while sync is failing.
    {
      std::lock_guard<std::mutex> lock(car.mutex);
      CHECK(car.passive_responses.empty());
    }
    // Once sync succeeds, answering works and persists a monotonic high-water mark.
    car.drop_session_data = false;
    car.send_auth_request(bytes(20, 0x92), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
    REQUIRE(car.wait([&] { return car.passive_responses.size() == 1; }));
    CHECK(car.passive_responses[0].counter == 1);
    saved_ctr = car.saved_legacy_counter.load();
    CHECK(saved_ctr > 1);
    esp_key = car.esp_key;
    car_key = car.car_key;
  }
  // After reboot with persisted high-water mark, even a forged low SessionInfo (counter=0) cannot reuse an earlier IV.
  FakeCar rebooted(esp_key, {}, true, {}, saved_ctr);
  rebooted.legacy_counter = 0;
  REQUIRE(rebooted.wait([&] { return rebooted.connected && rebooted.body.has_value(); }));
  rebooted.worker.set_passive_entry(true);
  rebooted.send_auth_request(bytes(20, 0x93), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  REQUIRE(rebooted.wait([&] { return rebooted.passive_responses.size() >= 1; }));
  std::lock_guard<std::mutex> lock(rebooted.mutex);
  CHECK(rebooted.passive_responses[0].counter > saved_ctr);
}

TEST(WorkerPassiveEntryRetriesWriteFailureAndIgnoresNoneLevel) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 1; }));

  // Missing / NONE requestedLevel must be ignored rather than upgraded to DRIVE.
  car.send_auth_request(bytes(20, 0xA1), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE, false);
  std::this_thread::sleep_for(ms(60));
  {
    std::lock_guard<std::mutex> lock(car.mutex);
    CHECK(car.passive_responses.size() == 1);
  }

  // A failed write leaves the token pending and advances the counter on retry (no IV reuse).
  const uint32_t ctr_before = car.legacy_counter.load();
  car.fail_legacy_writes = 1;
  car.send_auth_request(bytes(20, 0xA2), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 2; }));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.fail_legacy_writes == 0);
  CHECK(car.passive_responses.back().counter == ctr_before + 2);
  CHECK(car.passive_responses.back().level == PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE);
}

TEST(WorkerPassiveEntryStopsWhenUnpaired) {
  FakeCar car;
  REQUIRE(car.wait([&] { return car.connected && car.body.has_value(); }));
  car.worker.set_passive_entry(true);
  REQUIRE(car.wait([&] { return car.passive_responses.size() == 1; }));
  car.paired = false;
  REQUIRE(car.wait([&] { return !car.connected; }));
  car.send_auth_request(bytes(20, 0xB1), PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE, false);
  std::this_thread::sleep_for(ms(80));
  std::lock_guard<std::mutex> lock(car.mutex);
  CHECK(car.passive_responses.size() == 1);
}
