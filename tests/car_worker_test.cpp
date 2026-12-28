// Runs the component's worker on a PC against the simulated car (lib/vehicle-command/test/upstream/car.go), which uses
// Tesla's own code for the car's side.

#include <atomic>
#include <thread>

#include <sys/wait.h>
#include <unistd.h>

#include "car_worker.h"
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

  explicit FakeCar(const bytes &esp_key = {}, const bytes &known_car = {}, bool paired = true, Tamper tamper = {})
      : tamper(std::move(tamper)), worker(VIN, this, this), paired(paired) {
    this->worker.stored_key = esp_key;
    this->worker.car_key = known_car;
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
    if (!request.has_to_destination)
      return;  // a pairing request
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
      ::tesla::vcsec::FromVCSECMessage status;
      status.which_sub_message = VCSEC_FromVCSECMessage_vehicleStatus_tag;
      status.sub_message.vehicleStatus.vehicleSleepStatus =
          this->asleep ? VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_ASLEEP
                       : VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
      status.sub_message.vehicleStatus.vehicleLockState =
          this->locked ? VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_LOCKED
                       : VCSEC_VehicleLockState_E_VEHICLELOCKSTATE_UNLOCKED;
      this->body_reads++;
      universal::SetProtobufMessageAsBytes(&reply, proto::Marshal(status).first);
    } else if (!this->paired) {
      reply.has_signedMessageStatus = true;
      reply.signedMessageStatus.operation_status = UniversalMessage_OperationStatus_E_OPERATIONSTATUS_ERROR;
      reply.signedMessageStatus.signed_message_fault = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID;
    } else {
      auto [plaintext, err] = verifier->Verify(request);
      CHECK_OK(err);
      if (domain == ::tesla::protocol::DomainInfotainment) {
        ::tesla::carserver::Action action;
        CHECK_OK(proto::Unmarshal(plaintext, &action));
        if (this->ignore > 0) {
          this->ignore--;
          return;
        }
        if (this->mute && action.action_msg.vehicleAction.vehicle_action_msg.getVehicleData.has_getTirePressureState)
          return;
        auto response = std::make_unique<::tesla::carserver::Response>();
        response->has_actionStatus = true;
        if (action.action_msg.vehicleAction.vehicle_action_msg.getVehicleData.has_getChargeState)
          response->actionStatus.result = CarServer_OperationStatus_E_OPERATIONSTATUS_ERROR;  // it refuses this one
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

  void send_frame(const ::tesla::universal::RoutableMessage &message) {
    bytes out = ::tesla::proto::Marshal(message).first;
    const uint8_t size[] = {uint8_t(out.size() >> 8), uint8_t(out.size())};
    out.insert(out.begin(), size, size + 2);
    this->worker.receive(out);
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

  error WriteCharacteristic(const Context &, ByteView data) override {
    this->incoming.insert(this->incoming.end(), data.begin(), data.end());
    if (this->incoming.size() < 2 || this->incoming.size() < 2u + (this->incoming[0] << 8 | this->incoming[1]))
      return nullptr;
    const bytes message(this->incoming.begin() + 2, this->incoming.end());
    this->incoming.clear();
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

  const Tamper tamper;
  CarWorker worker;
  std::map<::tesla::universal::Domain, std::shared_ptr<::tesla::authentication::NativeECDHKey>> keys;
  std::map<::tesla::universal::Domain, std::unique_ptr<::tesla::authentication::Verifier>> verifiers;
  bytes incoming;
  std::mutex mutex;
  std::atomic<bool> paired, deaf{false}, asleep{false}, locked{false};
  std::atomic<bool> mute{false};  // no answer when asked for the tire pressure
  std::atomic<int> ignore{0};  // how many of the next requests to infotainment get no answer
  std::atomic<int> polls{0}, commands{0}, body_reads{0};
  bool connected{false};
  int connects{0}, car_keys{0};
  std::optional<BodyStatus> body;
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
