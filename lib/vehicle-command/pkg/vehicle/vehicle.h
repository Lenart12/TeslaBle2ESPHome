#pragma once
// Port of pkg/vehicle. Each group of methods below is implemented in the .cpp file named after its .go file.
// All methods of a Vehicle block until the car answers or ctx expires, and have to be called from one thread.
// Public keys are P-256 points in uncompressed form (65 bytes).
// pkg/cache is not ported, so NewVehicle has no sessionCache parameter and there are no methods for cached sessions.

#include "internal/authentication/native.h"
#include "internal/dispatcher/dispatcher.h"
#include "pkg/connector/connector.h"
#include "pkg/protocol/domains.h"
#include "pkg/protocol/error.h"

namespace tesla::vehicle {

using connector::AuthMethod;
using go::Context;
using universal::Domain;

/// A bitmask that controls what flags are set on requests.
constexpr uint32_t DefaultFlags = 1 << UniversalMessage_Flags_FLAG_ENCRYPT_RESPONSE;

constexpr uint32_t slotNone = 0xFFFFFFFF;

/// PIN codes must be four digits.
extern const error ErrInvalidPIN;
/// True if the pin is four digits.
bool IsValidPIN(const std::string &pin);

enum class Closure { Trunk, Frunk, Tonneau };

/// Values with the Back suffix are used for seat heater/cooler commands, and refer to the backrest. Backrest heaters are
/// only available on some Model S vehicles.
enum class SeatPosition {
  Unknown,
  FrontLeft,
  FrontRight,
  SecondRowLeft,
  SecondRowLeftBack,
  SecondRowCenter,
  SecondRowRight,
  SecondRowRightBack,
  ThirdRowLeft,
  ThirdRowRight,
};

enum class Level { Off, Low, Med, High };

enum class ChargingPolicy { Off, AllDays, Weekdays };

using ChargeSchedule = CarServer_ChargeSchedule;
using PreconditionSchedule = CarServer_PreconditionSchedule;
using ClimateKeeperMode = CarServer_HvacClimateKeeperAction_ClimateKeeperAction_E;
using ParentalControlsSetting = CarServer_ParentalControlsEnableSettingsAction_ParentalControlsSetting_E;

enum class StateCategory {
  Charge,
  Climate,
  Drive,
  Location,
  Closures,
  ChargeSchedule,
  PreconditioningSchedule,
  TirePressure,
  Media,
  MediaDetail,
  SoftwareUpdate,
  ParentalControls,
};

/// Reads whether a reply from VCSEC is the last one. The error is only used if it is.
using isTerminalTest = std::pair<bool, error> (*)(const vcsec::FromVCSECMessage &fromVCSEC);
using VCSECResult = std::pair<std::unique_ptr<vcsec::FromVCSECMessage>, error>;

/// Represents a Tesla vehicle.
class Vehicle {
 public:
  // ---- vehicle.go ----

  /// Sets the threshold used by the client to discard clock-synchronization messages from the vehicle that take too long
  /// to arrive.
  void SetMaxLatency(go::Duration latency) { this->dispatcher->SetMaxLatency(latency); }
  const std::string &VIN() const { return this->vin; }
  bool PrivateKeyAvailable() const { return this->keyAvailable; }
  /// Opens a connection to the vehicle.
  error Connect(const Context &ctx) { return this->dispatcher->Start(ctx); }
  std::pair<signatures::SessionInfo, error> SessionInfo(const Context &ctx, ByteView publicKey, Domain domain);
  /// Performs a handshake with the vehicle that allows the client to begin sending authenticated commands. This will
  /// fail if the client's public key has not been paired with the vehicle. If domains is empty, then the client will
  /// establish connections with all supported vehicle subsystems. A client that only interacts with VCSEC can avoid
  /// waking infotainment.
  error StartSession(const Context &ctx, const std::vector<Domain> &domains);
  /// Closes the connection, including the underlying Connector.
  void Disconnect();
  /// Sends a routable message that was authorized by a different entity. In most cases, you'll want to use Send instead.
  dispatcher::ReceiverResult SendMessage(const Context &ctx, universal::RoutableMessage *message);
  /// Sends a payload to the vehicle. This is a low-level method that most clients will not need. The method retries until
  /// the vehicle responds with a terminal result (success or non-transient failure) or ctx expires.
  std::pair<bytes, error> Send(const Context &ctx, Domain domain, ByteView payload, AuthMethod auth);
  error Wakeup(const Context &ctx) { return this->wakeupRKE(ctx); }

  // ---- vcsec.go ----

  error RemoteDrive(const Context &ctx);
  error AutoSecureVehicle(const Context &ctx);

  // ---- state.go ----

  /// Returns information about closures, locks, and infotainment sleep status. This works over BLE even when infotainment
  /// is asleep. The result is nullopt if the reply has no status.
  std::pair<std::optional<VCSEC_VehicleStatus>, error> BodyControllerState(const Context &ctx);
  /// Fetches vehicle information. The result is nullptr if the reply has no vehicle data.
  std::pair<std::shared_ptr<const carserver::VehicleData>, error> GetState(const Context &ctx, StateCategory category);

  // ---- infotainment.go ----

  /// Sends an authenticated "no-op" command to the vehicle. If the method returns nil, then the vehicle is online and
  /// recognizes the client's public key.
  error Ping(const Context &ctx);
  error VolumeUp(const Context &ctx) { return this->adjustVolume(ctx, 1); }
  error VolumeDown(const Context &ctx) { return this->adjustVolume(ctx, -1); }
  /// Sets the volume to a value between 0 and 10.
  error SetVolume(const Context &ctx, float volume);
  error MediaNextTrack(const Context &ctx);
  error MediaPreviousTrack(const Context &ctx);
  error MediaNextFavorite(const Context &ctx);
  error MediaPreviousFavorite(const Context &ctx);
  error ToggleMediaPlayback(const Context &ctx);
  error ScheduleSoftwareUpdate(const Context &ctx, go::Duration delay);
  error CancelSoftwareUpdate(const Context &ctx);
  error GetNearbyCharging(const Context &ctx);
  error SetVehicleName(const Context &ctx, const std::string &name);

  // ---- actions.go ----

  error ActuateTrunk(const Context &ctx);
  /// Opens the trunk, but note that CloseTrunk is not available on all vehicle types.
  error OpenTrunk(const Context &ctx);
  /// Not available on all vehicle types.
  error CloseTrunk(const Context &ctx);
  /// Opens the frunk. There is no remote way to close the frunk!
  error OpenFrunk(const Context &ctx);
  error HonkHorn(const Context &ctx);
  error FlashLights(const Context &ctx);
  error ChangeSunroofState(const Context &ctx, int32_t sunroofLevel);
  error CloseWindows(const Context &ctx);
  error VentWindows(const Context &ctx);
  error ChargePortClose(const Context &ctx);
  error ChargePortOpen(const Context &ctx);
  /// These three move a Cybertruck's tonneau. They have no effect on other vehicles.
  error OpenTonneau(const Context &ctx);
  error CloseTonneau(const Context &ctx);
  error StopTonneau(const Context &ctx);

  // ---- charge.go ----

  error AddChargeSchedule(const Context &ctx, const ChargeSchedule &schedule);
  error RemoveChargeSchedule(const Context &ctx, uint64_t id);
  error BatchRemoveChargeSchedules(const Context &ctx, bool home, bool work, bool other);
  error AddPreconditionSchedule(const Context &ctx, const PreconditionSchedule &schedule);
  error RemovePreconditionSchedule(const Context &ctx, uint64_t id);
  error BatchRemovePreconditionSchedules(const Context &ctx, bool home, bool work, bool other);
  error ChangeChargeLimit(const Context &ctx, int32_t chargeLimitPercent);
  error ChargeStart(const Context &ctx);
  error ChargeStop(const Context &ctx);
  error ChargeMaxRange(const Context &ctx);
  error SetChargingAmps(const Context &ctx, int32_t amps);
  error ChargeStandardRange(const Context &ctx);
  error OpenChargePort(const Context &ctx);
  error CloseChargePort(const Context &ctx);
  /// Tells the vehicle to charge based on an expected departure time. Set departAt and offPeakEndTime relative to
  /// midnight.
  error ScheduleDeparture(const Context &ctx, go::Duration departAt, go::Duration offPeakEndTime,
                          ChargingPolicy preconditioning, ChargingPolicy offpeak);
  /// Controls scheduled charging. To start charging at 2:00 AM every day, for example, set timeAfterMidnight to
  /// go::hours(2). See the Owner's Manual for more information.
  error ScheduleCharging(const Context &ctx, bool enabled, go::Duration timeAfterMidnight);
  error ClearScheduledDeparture(const Context &ctx);
  /// Reduces battery consumption. If the vehicle is forced to be in lower power mode due to low battery, this will return
  /// a low_power_mode_enforced error.
  error SetLowPowerMode(const Context &ctx, bool enable);
  /// Phone chargers, USB ports, and low voltage outlets remain powered after exit until the vehicle enters Low Power
  /// Mode. When enabled, this feature consumes additional energy even if no devices are connected.
  error SetKeepAccessoryPowerMode(const Context &ctx, bool enable);

  // ---- climate.go ----

  error SetSeatCooler(const Context &ctx, Level level, SeatPosition seat);
  error ClimateOn(const Context &ctx);
  error ClimateOff(const Context &ctx);
  error AutoSeatAndClimate(const Context &ctx, const std::vector<SeatPosition> &positions, bool enabled);
  error ChangeClimateTemp(const Context &ctx, float driverCelsius, float passengerCelsius);
  error SetSeatHeater(const Context &ctx, const std::map<SeatPosition, Level> &levels);
  error SetSteeringWheelHeater(const Context &ctx, bool enabled);
  error SetPreconditioningMax(const Context &ctx, bool enabled, bool manualOverride);
  error SetBioweaponDefenseMode(const Context &ctx, bool enabled, bool manualOverride);
  error SetCabinOverheatProtection(const Context &ctx, bool enabled, bool fanOnly);
  error SetCabinOverheatProtectionTemperature(const Context &ctx, Level level);
  error SetClimateKeeperMode(const Context &ctx, ClimateKeeperMode mode, bool override_);

  // ---- security.go ----

  /// Enters the vehicle's Valet Mode. This sets certain restrictions but disables PIN to Drive. Consult the Owner's
  /// Manual for details. The PIN must be a four-digit string.
  error EnableValetMode(const Context &ctx, const std::string &pin) { return this->SetValetMode(ctx, true, pin); }
  error DisableValetMode(const Context &ctx) { return this->SetValetMode(ctx, false, ""); }
  /// Deprecated by Tesla: use EnableValetMode or DisableValetMode.
  error SetValetMode(const Context &ctx, bool on, const std::string &valetPassword);
  error ResetValetPin(const Context &ctx);
  /// Deprecated by Tesla: use ClearPINToDrive.
  error ResetPIN(const Context &ctx);
  error ActivateSpeedLimit(const Context &ctx, const std::string &speedLimitPin);
  error DeactivateSpeedLimit(const Context &ctx, const std::string &speedLimitPin);
  error ClearSpeedLimitPINAdminAction(const Context &ctx);
  error SpeedLimitSetLimitMPH(const Context &ctx, double speedLimitMPH);
  error ClearSpeedLimitPIN(const Context &ctx, const std::string &speedLimitPin);
  error SetSentryMode(const Context &ctx, bool state);
  /// Tesla recommends avoiding this command unless you manage a fleet of vehicles and understand the implications. See
  /// https://developer.tesla.com/docs/fleet-api/endpoints/vehicle-commands#guest-mode
  error SetGuestMode(const Context &ctx, bool enabled);
  /// Disables the PIN to Drive feature and clears the saved PIN.
  error ClearPINToDrive(const Context &ctx);
  /// Only works through the Fleet API, so this always returns ErrRequiresEncryption.
  error SetPINToDrive(const Context &ctx, bool enabled, const std::string &pin);
  error TriggerHomelink(const Context &ctx, float latitude, float longitude);
  /// Adds a public key to the vehicle's whitelist. If isOwner is true, the new key can authorize changes to vehicle
  /// access controls, such as adding/removing other keys.
  error AddKey(const Context &ctx, ByteView publicKey, bool isOwner, VCSEC_KeyFormFactor formFactor);
  error AddKeyWithRole(const Context &ctx, ByteView publicKey, Keys_Role role, VCSEC_KeyFormFactor formFactor);
  error RemoveKey(const Context &ctx, ByteView publicKey);
  /// The reply holds a whitelistInfo or whitelistEntryInfo, if the vehicle sent one.
  VCSECResult KeySummary(const Context &ctx);
  VCSECResult KeyInfoBySlot(const Context &ctx, uint32_t slot);
  error Lock(const Context &ctx);
  error Unlock(const Context &ctx);
  /// Sends an add-key request to the vehicle over BLE. The user must approve the request by tapping their NFC card on the
  /// center console and then confirming their intent on the vehicle UI. This function returns nil as soon as the request
  /// is transmitted, which does not guarantee the user has approved the request. Clients can check if publicKey has been
  /// enrolled by attempting to call SessionInfo.
  error SendAddKeyRequest(const Context &ctx, ByteView publicKey, bool isOwner, VCSEC_KeyFormFactor formFactor);
  error SendAddKeyRequestWithRole(const Context &ctx, ByteView publicKey, Keys_Role role,
                                  VCSEC_KeyFormFactor formFactor);
  /// Enables parental controls with the given PIN. Parental control policies cannot be updated when parental controls are
  /// active. If a PIN was set earlier, the same PIN must be used when re-enabling.
  error ParentalControlsActivate(const Context &ctx, const std::string &pin);
  /// Requires the current PIN.
  error ParentalControlsDeactivate(const Context &ctx, const std::string &pin);
  /// Fails with parental_controls_active if parental controls are already active.
  error ParentalControlsEnableSetting(const Context &ctx, ParentalControlsSetting setting, bool enable);
  /// Fails with parental_controls_active if parental controls are already active.
  error ParentalControlsSetSpeedLimit(const Context &ctx, double limitMPH);
  error ParentalControlsClearPIN(const Context &ctx);
  /// Erases user data created while in Guest Mode. This command has no effect unless the vehicle is currently in Guest
  /// Mode.
  error EraseGuestData(const Context &ctx);

  // ---- Unexported in Go ----

  dispatcher::ReceiverResult getReceiver(const Context &ctx, Domain domain, ByteView payload, AuthMethod auth);
  std::pair<bytes, error> trySend(const Context &ctx, Domain domain, ByteView payload, AuthMethod auth);
  VCSECResult readUntil(const Context &ctx, protocol::Receiver *recv, isTerminalTest done);
  /// Sends a payload to VCSEC, retrying as appropriate, and returns nil if the command succeeded.
  VCSECResult getVCSECResult(const Context &ctx, ByteView payload, AuthMethod auth, isTerminalTest done);
  VCSECResult getVCSECInfo(const Context &ctx, VCSEC_InformationRequestType requestType, uint32_t keySlot);
  error executeWhitelistOperation(const Context &ctx, ByteView payload);
  error executeRKEAction(const Context &ctx, VCSEC_RKEAction_E action);
  error wakeupRKE(const Context &ctx);
  error executeClosureAction(const Context &ctx, VCSEC_ClosureMoveType_E action, Closure closure);
  std::pair<std::shared_ptr<carserver::Response>, error> getCarServerResponse(const Context &ctx,
                                                                               const carserver::Action &action);
  error executeCarServerAction(const Context &ctx, const carserver::Action &action);
  error adjustVolume(const Context &ctx, int32_t delta);

  uint32_t Flags{DefaultFlags};
  std::unique_ptr<dispatcher::sender> dispatcher;
  std::string vin;
  connector::Connector *conn{nullptr};
  AuthMethod authMethod{AuthMethod::None};
  bool keyAvailable{false};
};

/// Creates a new Vehicle. The privateKey may be nullptr. conn has to outlive the Vehicle.
std::pair<std::unique_ptr<Vehicle>, error> NewVehicle(connector::Connector *conn,
                                                      std::shared_ptr<authentication::ECDHPrivateKey> privateKey);

vcsec::UnsignedMessage addKeyPayload(ByteView publicKey, Keys_Role role, VCSEC_KeyFormFactor formFactor);

}  // namespace tesla::vehicle

/// Declares `action`, a carserver::Action with an empty vehicle action, and `request`, a reference to that vehicle
/// action.
#define TESLA_VEHICLE_ACTION(field) \
  carserver::Action action; \
  action.which_action_msg = CarServer_Action_vehicleAction_tag; \
  action.action_msg.vehicleAction.which_vehicle_action_msg = CarServer_VehicleAction_##field##_tag; \
  [[maybe_unused]] auto &request = action.action_msg.vehicleAction.vehicle_action_msg.field
