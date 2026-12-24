// Ports of pkg/vehicle/*_test.go, plus comparisons with Tesla's own library (see upstream/generate.sh)

#include <fstream>
#include <regex>
#include <thread>

#include <sys/wait.h>
#include <unistd.h>

#include "pkg/connector/ble/ble.h"
#include "pkg/vehicle/vehicle.h"
#include "testing.h"

using namespace tesla;
using namespace tesla::vehicle;
using universal::RoutableMessage;

namespace {

bytes testPublicKey() {
  return {0x04, 0x2a, 0x01, 0xe3, 0x08, 0x84, 0x64, 0xb5, 0xe9, 0xf7, 0x2d, 0x68, 0x79, 0x52, 0x27, 0xb2, 0xe9,
          0x6b, 0xdc, 0x05, 0xb4, 0x79, 0x6d, 0xd5, 0xa2, 0xcf, 0xc8, 0x6d, 0xa4, 0xde, 0x23, 0x37, 0xb8, 0xb2,
          0xaf, 0x69, 0x65, 0xea, 0xc9, 0x2e, 0x64, 0xc0, 0xfc, 0xdb, 0x8c, 0x5a, 0x07, 0xb7, 0x64, 0xce, 0x6a,
          0x01, 0xf4, 0x91, 0xef, 0xc5, 0x50, 0x88, 0xb5, 0xe1, 0x98, 0x5f, 0x30, 0x4e, 0x63};
}

struct testSender : dispatcher::sender {
  struct testReceiver : protocol::Receiver {
    explicit testReceiver(testSender *parent) : parent(parent) {}
    go::Chan<RoutableMessage> &Recv() override {
      if (this->parent->fixedResponse) {
        RoutableMessage response;
        this->parent->fixedResponse(response);
        this->parent->ch.TrySend(std::move(response));
      }
      return this->parent->ch;
    }
    testSender *parent;
  };

  bool ProcessNext() override { return false; }
  bool Pending() const override { return false; }
  error Start(const Context &) override { return nullptr; }
  void Stop() override {}
  void ClearSessions() override {}
  ByteView RemotePublicKey(universal::Domain) const override { return {}; }
  go::Duration RetryInterval() const override { return go::milliseconds(1); }
  void SetMaxLatency(go::Duration) override {}
  static error pop(std::vector<error> *queue) {
    if (queue->empty())
      return nullptr;
    error err = queue->front();
    queue->erase(queue->begin());
    return err;
  }
  error StartSessions(const Context &, const std::vector<Domain> &) override { return pop(&this->ConnectionErrors); }
  dispatcher::ReceiverResult Send(const Context &, RoutableMessage *message, AuthMethod auth) override {
    char prefix[32];
    std::snprintf(prefix, sizeof(prefix), "%d %d %d ", int(universal::ToDomain(*message)), int(auth),
                  int(message->flags));
    this->line = prefix + Hex(universal::GetProtobufMessageAsBytes(*message));
    if (this->SendError != nullptr)
      return {nullptr, this->SendError};
    if (error err = pop(&this->errQueue))
      return {nullptr, err};
    return {std::make_unique<testReceiver>(this), nullptr};
  }
  void EnqueueVCSEC(const vcsec::FromVCSECMessage &payload) {
    RoutableMessage response;
    universal::SetProtobufMessageAsBytes(&response, proto::Marshal(payload).first);
    CHECK(this->ch.TrySend(std::move(response)));
  }

  std::string line;
  std::function<void(RoutableMessage &)> fixedResponse;
  go::Chan<RoutableMessage> ch{5};
  error SendError;
  std::vector<error> errQueue, ConnectionErrors;
};

std::pair<Vehicle, testSender *> newTestVehicle() {
  auto dispatch = std::make_unique<testSender>();
  testSender *raw = dispatch.get();
  Vehicle vehicle;
  vehicle.dispatcher = std::move(dispatch);
  vehicle.authMethod = AuthMethod::GCM;
  return {std::move(vehicle), raw};
}

Context withTimeout(go::Duration timeout) { return Context::WithTimeout(Context::Background(), timeout); }
error commandError(const error &err, bool success, bool temporary) {
  return std::make_shared<protocol::CommandError>(err, success, temporary);
}

const error errFatal = errors::New("test: mine more minerals");
const error errCaptured = errors::New("captured");
constexpr auto vcsecDomain = UniversalMessage_Domain_DOMAIN_VEHICLE_SECURITY;

}  // namespace

// ---- vehicle_test.go ----

TEST(VehicleStartSession) {
  auto [vehicle, dispatch] = newTestVehicle();
  dispatch->ConnectionErrors = {commandError(errFatal, false, false)};
  CHECK_IS(vehicle.StartSession(withTimeout(go::seconds(1)), {}), errFatal);
  dispatch->ConnectionErrors = {commandError(errFatal, false, true)};
  CHECK_OK(vehicle.StartSession(withTimeout(go::seconds(1)), {}));
  dispatch->ConnectionErrors.assign(6, commandError(errFatal, false, true));
  const auto ctx = Context::WithCancel(Context::Background());
  ctx.Cancel();
  CHECK_IS(vehicle.StartSession(ctx, {}), go::Canceled);
}

TEST(VehicleSendError) {
  auto [vehicle, dispatch] = newTestVehicle();
  dispatch->errQueue = {commandError(errCaptured, false, true), commandError(errFatal, false, false)};
  CHECK_IS(vehicle.Send(Context::Background(), vcsecDomain, {}, AuthMethod::None).second, errFatal);
}

TEST(VehicleTimeouts) {
  auto [vehicle, dispatch] = newTestVehicle();
  const auto ms = go::milliseconds(1);
  // No response
  error err = vehicle.Send(withTimeout(ms), vcsecDomain, {}, AuthMethod::None).second;
  CHECK_IS(err, go::DeadlineExceeded);
  CHECK(protocol::MayHaveSucceeded(err));
  // The car stays busy
  dispatch->fixedResponse = [](RoutableMessage &m) {
    m.has_signedMessageStatus = true;
    m.signedMessageStatus.operation_status = UniversalMessage_OperationStatus_E_OPERATIONSTATUS_WAIT;
    m.signedMessageStatus.signed_message_fault = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_BUSY;
  };
  CHECK_IS(vehicle.Send(withTimeout(ms), vcsecDomain, {}, AuthMethod::None).second, go::DeadlineExceeded);
  // Sending fails
  dispatch->SendError = commandError(errFatal, false, true);
  CHECK_IS(vehicle.Send(withTimeout(ms), vcsecDomain, {}, AuthMethod::None).second, go::DeadlineExceeded);
}

TEST(VehicleRetryFail) {
  auto [vehicle, dispatch] = newTestVehicle();
  for (auto fault : {UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_BUSY,
                     UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INCORRECT_EPOCH,
                     UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_TIME_EXPIRED,
                     UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INSUFFICIENT_PRIVILEGES})
    dispatch->errQueue.push_back(std::make_shared<protocol::RoutableMessageError>(fault));
  error err = vehicle.Send(withTimeout(go::seconds(5)), vcsecDomain, {}, AuthMethod::None).second;
  const auto *fault = errors::As<protocol::RoutableMessageError>(err);
  REQUIRE(fault != nullptr);
  CHECK(fault->Code == UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INSUFFICIENT_PRIVILEGES);
}

// ---- vcsec_test.go, security_test.go ----

TEST(NominalVCSECError) {
  auto [vehicle, dispatch] = newTestVehicle();
  const auto ctx = withTimeout(go::seconds(1));
  dispatch->fixedResponse = [](RoutableMessage &m) {
    vcsec::FromVCSECMessage payload;
    payload.which_sub_message = VCSEC_FromVCSECMessage_nominalError_tag;
    payload.sub_message.nominalError.genericError = Errors_GenericError_E_GENERICERROR_VEHICLE_NOT_IN_PARK;
    universal::SetProtobufMessageAsBytes(&m, proto::Marshal(payload).first);
  };
  for (const error &err : {vehicle.AddKey(ctx, testPublicKey(), true, {}), vehicle.RemoveKey(ctx, testPublicKey()),
                           vehicle.Lock(ctx)}) {
    const auto *nominal = errors::As<protocol::NominalVCSECError>(err);
    REQUIRE(nominal != nullptr);
    CHECK(nominal->Details.genericError == Errors_GenericError_E_GENERICERROR_VEHICLE_NOT_IN_PARK);
    CHECK(protocol::IsNominalError(err) && !protocol::MayHaveSucceeded(err) && !protocol::Temporary(err));
  }
}

TEST(GibberishVCSECResponse) {
  auto [vehicle, dispatch] = newTestVehicle();
  const auto ctx = withTimeout(go::seconds(1));
  dispatch->fixedResponse = [](RoutableMessage &m) { universal::SetProtobufMessageAsBytes(&m, bytes{0xFF}); };
  CHECK_IS(vehicle.AddKey(ctx, testPublicKey(), true, {}), protocol::ErrBadResponse);
  CHECK_IS(vehicle.RemoveKey(ctx, testPublicKey()), protocol::ErrBadResponse);
  CHECK_IS(vehicle.Lock(ctx), protocol::ErrBadResponse);
  CHECK(vehicle.HonkHorn(ctx) != nullptr);
  CHECK_IS(vehicle.AddKey(ctx, bytes(64), true, {}), protocol::ErrInvalidPublicKey);
}

TEST(WhitelistOperationError) {
  auto [vehicle, dispatch] = newTestVehicle();
  vcsec::FromVCSECMessage busy, authenticated, full;
  busy.which_sub_message = authenticated.which_sub_message = full.which_sub_message =
      VCSEC_FromVCSECMessage_commandStatus_tag;
  busy.sub_message.commandStatus.operationStatus = VCSEC_OperationStatus_E_OPERATIONSTATUS_WAIT;
  authenticated.sub_message.commandStatus.which_sub_message = VCSEC_CommandStatus_signedMessageStatus_tag;
  authenticated.sub_message.commandStatus.sub_message.signedMessageStatus.counter = 1337;
  full.sub_message.commandStatus.operationStatus = VCSEC_OperationStatus_E_OPERATIONSTATUS_ERROR;
  full.sub_message.commandStatus.which_sub_message = VCSEC_CommandStatus_whitelistOperationStatus_tag;
  full.sub_message.commandStatus.sub_message.whitelistOperationStatus.whitelistOperationInformation =
      VCSEC_WhitelistOperation_information_E_WHITELISTOPERATION_INFORMATION_WHITELIST_FULL;
  dispatch->EnqueueVCSEC(busy);
  dispatch->EnqueueVCSEC(busy);
  dispatch->EnqueueVCSEC(authenticated);
  dispatch->EnqueueVCSEC(full);
  error err = vehicle.AddKey(withTimeout(go::seconds(5)), testPublicKey(), true, {});
  const auto *keychain = errors::As<protocol::KeychainError>(err);
  REQUIRE(keychain != nullptr);
  CHECK(keychain->Code == VCSEC_WhitelistOperation_information_E_WHITELISTOPERATION_INFORMATION_WHITELIST_FULL);
}

TEST(CarServerError) {
  auto [vehicle, dispatch] = newTestVehicle();
  dispatch->fixedResponse = [](RoutableMessage &m) {
    carserver::Response response;
    response.has_actionStatus = true;
    response.actionStatus.result = CarServer_OperationStatus_E_OPERATIONSTATUS_ERROR;
    response.actionStatus.has_result_reason = true;
    response.actionStatus.result_reason.which_reason = CarServer_ResultReason_plain_text_tag;
    proto::SetString(response.actionStatus.result_reason.reason.plain_text, "already off");
    universal::SetProtobufMessageAsBytes(&m, proto::Marshal(response).first);
  };
  const auto ctx = withTimeout(go::seconds(1));
  error err = vehicle.ChargeStop(ctx);
  CHECK(protocol::IsNominalError(err));
  CHECK(testing::Describe(err) == "car could not execute command: already off");
  CHECK_OK(vehicle.DisableValetMode(ctx));
}

TEST(ValidPIN) {
  for (const char *pin : {"0000", "0123", "4569"})
    CHECK(IsValidPIN(pin));
  for (const char *pin : {"", "123a", "12345", "1", "four"})
    CHECK(!IsValidPIN(pin));
}

TEST(RejectedArguments) {
  auto [vehicle, dispatch] = newTestVehicle();
  const auto ctx = withTimeout(go::seconds(1));
  CHECK_IS(vehicle.EnableValetMode(ctx, "12"), ErrInvalidPIN);
  CHECK_IS(vehicle.ParentalControlsActivate(ctx, "12"), ErrInvalidPIN);
  CHECK_IS(vehicle.SetPINToDrive(ctx, true, "1234"), protocol::ErrRequiresEncryption);
  CHECK(vehicle.SetVolume(ctx, 10.5) != nullptr && vehicle.SetVolume(ctx, -1) != nullptr);
  CHECK(vehicle.SetSeatCooler(ctx, Level::Low, SeatPosition::ThirdRowLeft) != nullptr);
  CHECK(vehicle.ScheduleDeparture(ctx, go::hours(25), {}, {}, {}) != nullptr);
  CHECK(vehicle.GetState(ctx, StateCategory(99)).second != nullptr);
  CHECK(dispatch->line.empty());
}

// ---- Every command, byte for byte like Tesla's library ----

namespace {
struct captureConn : connector::Connector {
  go::Chan<bytes> &Receive() override { return this->chan; }
  const std::string &VIN() const override { return this->vin; }
  void Close() override {}
  AuthMethod PreferredAuthMethod() const override { return AuthMethod::GCM; }
  go::Duration RetryInterval() const override { return go::milliseconds(1); }
  go::Duration AllowedLatency() const override { return go::seconds(1); }
  error Send(const Context &, ByteView buffer) override {
    *this->line = "raw " + Hex(buffer);
    return nullptr;
  }
  std::string *line;
  std::string vin;
  go::Chan<bytes> chan{1};
};
}  // namespace

TEST(CommandsMatchUpstream) {
  auto [v, dispatch] = newTestVehicle();
  dispatch->SendError = errCaptured;
  captureConn conn;
  conn.line = &dispatch->line;
  v.conn = &conn;
  const auto ctx = Context::Background();
  std::ifstream golden(TESTDATA "/commands.txt");
  const std::regex metadataBeforeKey("(3202[0-9a-f]{4})(2a47[0-9a-f]{142})");
  int count = 0;
  auto add = [&, &v = v, dispatch = dispatch](const std::string &name, const error &err) {
    if (err != nullptr && !errors::Is(err, errCaptured))
      testing::Fail(__FILE__, __LINE__, name + ": " + err->String());
    std::string expected;
    std::getline(golden, expected);
    // Go writes the fields of a oneof last, nanopb by number. Both are valid, so swap metadataForKey and the added key.
    expected = std::regex_replace(expected, metadataBeforeKey, "$2$1");
    if (name + " " + dispatch->line != expected)
      testing::Fail(__FILE__, __LINE__, name + " " + dispatch->line + "\n      Tesla: " + expected);
    count++;
  };
  std::string home = "Home", work = "Work";

#define ADD(method, ...) add(#method, v.method(ctx __VA_OPT__(, ) __VA_ARGS__))
#define ADD_AS(name, method, ...) add(name, v.method(ctx __VA_OPT__(, ) __VA_ARGS__))
  ADD(Wakeup);
  ADD(RemoteDrive);
  ADD(AutoSecureVehicle);
  add("BodyControllerState", v.BodyControllerState(ctx).second);
  for (int i = 0; i <= int(StateCategory::ParentalControls); i++)
    add("GetState" + std::to_string(i), v.GetState(ctx, StateCategory(i)).second);
  ADD(Ping);
  ADD(VolumeUp);
  ADD(VolumeDown);
  ADD(SetVolume, 2.5);
  ADD_AS("SetVolume0", SetVolume, 0);
  ADD(MediaNextTrack);
  ADD(MediaPreviousTrack);
  ADD(MediaNextFavorite);
  ADD(MediaPreviousFavorite);
  ADD(ToggleMediaPlayback);
  ADD(ScheduleSoftwareUpdate, go::seconds(90));
  ADD(CancelSoftwareUpdate);
  ADD(GetNearbyCharging);
  ADD(SetVehicleName, "Čuk");
  ADD_AS("SetVehicleNameEmpty", SetVehicleName, "");
  ADD(ActuateTrunk);
  ADD(OpenTrunk);
  ADD(CloseTrunk);
  ADD(OpenFrunk);
  ADD(HonkHorn);
  ADD(FlashLights);
  ADD(ChangeSunroofState, 40);
  ADD(CloseWindows);
  ADD(VentWindows);
  ADD(ChargePortClose);
  ADD(ChargePortOpen);
  ADD(OpenTonneau);
  ADD(CloseTonneau);
  ADD(StopTonneau);
  ADD(AddChargeSchedule, {.id = 1700000000, .name = home.data(), .days_of_week = 127, .start_enabled = true,
                          .start_time = 60, .end_enabled = true, .end_time = 360, .one_time = true, .enabled = true,
                          .latitude = 46.05, .longitude = 14.5});
  ADD(RemoveChargeSchedule, 1700000000);
  ADD(BatchRemoveChargeSchedules, true, false, true);
  ADD(AddPreconditionSchedule, {.id = 5, .name = work.data(), .days_of_week = 31, .precondition_time = 420,
                                .one_time = false, .enabled = true, .latitude = -1.5, .longitude = 2.25});
  ADD(RemovePreconditionSchedule, 5);
  ADD(BatchRemovePreconditionSchedules, false, true, false);
  ADD(ChangeChargeLimit, 80);
  ADD(ChargeStart);
  ADD(ChargeStop);
  ADD(ChargeMaxRange);
  ADD(SetChargingAmps, 16);
  ADD_AS("SetChargingAmps0", SetChargingAmps, 0);
  ADD(ChargeStandardRange);
  ADD(OpenChargePort);
  ADD(CloseChargePort);
  for (int p = 0; p < 3; p++) {
    for (int o = 0; o < 3; o++)
      ADD_AS("ScheduleDeparture" + std::to_string(p) + std::to_string(o), ScheduleDeparture, go::hours(7),
             go::hours(5), ChargingPolicy(p), ChargingPolicy(o));
  }
  ADD(ScheduleCharging, true, go::hours(2));
  ADD_AS("ScheduleChargingOff", ScheduleCharging, false, {});
  ADD(ClearScheduledDeparture);
  ADD(SetLowPowerMode, true);
  ADD(SetKeepAccessoryPowerMode, true);
  for (int level = 0; level < 4; level++)
    ADD_AS("SetSeatCooler" + std::to_string(level), SetSeatCooler, Level(level), SeatPosition::FrontRight);
  ADD_AS("SetSeatCoolerLeft", SetSeatCooler, Level::Low, SeatPosition::FrontLeft);
  ADD(ClimateOn);
  ADD(ClimateOff);
  ADD(AutoSeatAndClimate,
      {SeatPosition::FrontLeft, SeatPosition::ThirdRowLeft, SeatPosition::FrontRight, SeatPosition::Unknown}, true);
  ADD(ChangeClimateTemp, 21.5, 20);
  for (int seat = 0; seat <= int(SeatPosition::ThirdRowRight); seat++)
    ADD_AS("SetSeatHeater" + std::to_string(seat), SetSeatHeater, {{SeatPosition(seat), Level(seat % 4)}});
  ADD(SetSteeringWheelHeater, true);
  ADD(SetPreconditioningMax, true, false);
  ADD(SetBioweaponDefenseMode, true, true);
  ADD(SetCabinOverheatProtection, true, true);
  ADD(SetCabinOverheatProtectionTemperature, Level::Med);
  ADD(SetClimateKeeperMode, CarServer_HvacClimateKeeperAction_ClimateKeeperAction_E_ClimateKeeperAction_Dog, true);
  ADD(EnableValetMode, "1234");
  ADD(DisableValetMode);
  ADD(ResetValetPin);
  ADD(ResetPIN);
  ADD(ActivateSpeedLimit, "1234");
  ADD(DeactivateSpeedLimit, "1234");
  ADD(ClearSpeedLimitPINAdminAction);
  ADD(SpeedLimitSetLimitMPH, 65.5);
  ADD(ClearSpeedLimitPIN, "1234");
  ADD(SetSentryMode, true);
  ADD_AS("SetSentryModeOff", SetSentryMode, false);
  ADD(SetGuestMode, true);
  ADD(ClearPINToDrive);
  ADD(TriggerHomelink, 46.05, 14.5);
  ADD(AddKey, testPublicKey(), true, VCSEC_KeyFormFactor_KEY_FORM_FACTOR_CLOUD_KEY);
  ADD_AS("AddKeyDriver", AddKey, testPublicKey(), false, VCSEC_KeyFormFactor_KEY_FORM_FACTOR_NFC_CARD);
  ADD(RemoveKey, testPublicKey());
  add("KeySummary", v.KeySummary(ctx).second);
  add("KeyInfoBySlot", v.KeyInfoBySlot(ctx, 3).second);
  add("KeyInfoBySlot0", v.KeyInfoBySlot(ctx, 0).second);
  ADD(Lock);
  ADD(Unlock);
  ADD(SendAddKeyRequest, testPublicKey(), true, VCSEC_KeyFormFactor_KEY_FORM_FACTOR_CLOUD_KEY);
  ADD(SendAddKeyRequestWithRole, testPublicKey(), Keys_Role_ROLE_CHARGING_MANAGER,
      VCSEC_KeyFormFactor_KEY_FORM_FACTOR_CLOUD_KEY);
  ADD(ParentalControlsActivate, "1234");
  ADD(ParentalControlsDeactivate, "1234");
  ADD(ParentalControlsEnableSetting,
      CarServer_ParentalControlsEnableSettingsAction_ParentalControlsSetting_E_Curfew, true);
  ADD(ParentalControlsSetSpeedLimit, 80);
  ADD(ParentalControlsClearPIN);
  ADD(EraseGuestData);
  std::string extra;
  CHECK(!std::getline(golden, extra));
  std::printf("    %d payloads\n", count);
}

// ---- A whole conversation with a car that runs Tesla's code ----

namespace {
/// The BLE link: two pipes to the simulated car.
struct pipeClient : ble::Client {
  error WriteCharacteristic(const Context &, ByteView data) override {
    CHECK(::write(this->to, data.data(), data.size()) == ssize_t(data.size()));
    return nullptr;
  }
  void CancelConnection() override {}
  int to{-1};
};
}  // namespace

TEST(Interop) {
  const char *car = std::getenv("CAR");  // main() checks that it is set
  int to[2], from[2];
  REQUIRE(pipe(to) == 0 && pipe(from) == 0);
  const pid_t pid = fork();
  if (pid == 0) {
    dup2(to[0], 0);
    dup2(from[1], 1);
    for (int fd : {to[0], to[1], from[0], from[1]})
      close(fd);
    execl(car, car, nullptr);
    _exit(127);
  }
  close(to[0]);
  close(from[1]);
  pipeClient client;
  client.to = to[1];
  ble::Connection conn("5YJ30123456789ABC", &client);
  conn.Reset(247);
  std::thread notify([&] {
    uint8_t buffer[100];
    for (ssize_t n; (n = ::read(from[0], buffer, sizeof(buffer))) > 0;)
      conn.rx({buffer, size_t(n)});
  });

  auto key = authentication::NewECDHPrivateKey().first;
  {
    auto [v, err] = NewVehicle(&conn, key);
    const auto ctx = withTimeout(go::seconds(20));
    CHECK_OK(err);
    CHECK_OK(v->Connect(ctx));
    CHECK_OK(v->StartSession(ctx, {}));
    CHECK_OK(v->Unlock(ctx));
    CHECK_OK(v->Lock(ctx));  // the car restarts before this one, so it takes a resync and a retry
    auto [state, stateErr] = v->GetState(ctx, StateCategory::Charge);
    CHECK_OK(stateErr);
    REQUIRE(state != nullptr);
    CHECK(state->has_charge_state && state->charge_state.which_optional_battery_level != 0 &&
          state->charge_state.optional_battery_level.battery_level == 77);
    CHECK(testing::Describe(v->SetVehicleName(ctx, "Čuk")) == "car could not execute command: no Čuk");
    for (int i = 0; i < 100; i++)
      CHECK_OK(v->Ping(ctx));
  }
  close(to[1]);
  int status;
  waitpid(pid, &status, 0);
  CHECK(status == 0);
  notify.join();
  close(from[0]);
}
