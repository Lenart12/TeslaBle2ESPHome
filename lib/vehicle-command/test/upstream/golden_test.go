package vehicle

// Writes the payload of every command, as built by Tesla's own library. See generate.sh.

import (
	"context"
	"errors"
	"fmt"
	"os"
	"testing"
	"time"

	"github.com/teslamotors/vehicle-command/internal/dispatcher"
	"github.com/teslamotors/vehicle-command/pkg/connector"
	"github.com/teslamotors/vehicle-command/pkg/protocol"
	carserver "github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/carserver"
	"github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/keys"
	universal "github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/universalmessage"
	"github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/vcsec"
)

var errCaptured = errors.New("captured")

type capture struct{ line string }

func (c *capture) Start(context.Context) error                               { return nil }
func (c *capture) Stop()                                                     {}
func (c *capture) StartSessions(context.Context, []universal.Domain) error   { return nil }
func (c *capture) Cache() []dispatcher.CacheEntry                            { return nil }
func (c *capture) LoadCache([]dispatcher.CacheEntry) error                   { return nil }
func (c *capture) RetryInterval() time.Duration                              { return time.Millisecond }
func (c *capture) SetMaxLatency(time.Duration)                               {}
func (c *capture) Send(_ context.Context, m *universal.RoutableMessage, auth connector.AuthMethod) (protocol.Receiver, error) {
	c.line = fmt.Sprintf("%d %d %d %x", m.GetToDestination().GetDomain(), auth, m.Flags, m.GetProtobufMessageAsBytes())
	return nil, errCaptured
}

type captureConn struct {
	connector.Connector
	parent *capture
}

func (c *captureConn) Send(_ context.Context, b []byte) error {
	c.parent.line = fmt.Sprintf("raw %x", b)
	return nil
}

func TestGolden(t *testing.T) {
	c := &capture{}
	v := &Vehicle{Flags: DefaultFlags, dispatcher: c, conn: &captureConn{parent: c}, authMethod: connector.AuthMethodGCM}
	ctx := context.Background()
	out, err := os.Create(os.Getenv("GOLDEN"))
	if err != nil {
		t.Fatal(err)
	}
	defer out.Close()
	add := func(name string, err error) {
		if err != nil && !errors.Is(err, errCaptured) {
			t.Fatalf("%s: %s", name, err)
		}
		fmt.Fprintf(out, "%s %s\n", name, c.line)
	}
	second := func(_ any, err error) error { return err }

	add("Wakeup", v.Wakeup(ctx))
	add("RemoteDrive", v.RemoteDrive(ctx))
	add("AutoSecureVehicle", v.AutoSecureVehicle(ctx))
	add("BodyControllerState", second(v.BodyControllerState(ctx)))
	for category := StateCategoryCharge; category <= StateCategoryParentalControls; category++ {
		add(fmt.Sprintf("GetState%d", category), second(v.GetState(ctx, category)))
	}
	add("Ping", v.Ping(ctx))
	add("VolumeUp", v.VolumeUp(ctx))
	add("VolumeDown", v.VolumeDown(ctx))
	add("SetVolume", v.SetVolume(ctx, 2.5))
	add("SetVolume0", v.SetVolume(ctx, 0))
	add("MediaNextTrack", v.MediaNextTrack(ctx))
	add("MediaPreviousTrack", v.MediaPreviousTrack(ctx))
	add("MediaNextFavorite", v.MediaNextFavorite(ctx))
	add("MediaPreviousFavorite", v.MediaPreviousFavorite(ctx))
	add("ToggleMediaPlayback", v.ToggleMediaPlayback(ctx))
	add("ScheduleSoftwareUpdate", v.ScheduleSoftwareUpdate(ctx, 90*time.Second))
	add("CancelSoftwareUpdate", v.CancelSoftwareUpdate(ctx))
	add("GetNearbyCharging", v.GetNearbyCharging(ctx))
	add("SetVehicleName", v.SetVehicleName(ctx, "Čuk"))
	add("SetVehicleNameEmpty", v.SetVehicleName(ctx, ""))
	add("ActuateTrunk", v.ActuateTrunk(ctx))
	add("OpenTrunk", v.OpenTrunk(ctx))
	add("CloseTrunk", v.CloseTrunk(ctx))
	add("OpenFrunk", v.OpenFrunk(ctx))
	add("HonkHorn", v.HonkHorn(ctx))
	add("FlashLights", v.FlashLights(ctx))
	add("ChangeSunroofState", v.ChangeSunroofState(ctx, 40))
	add("CloseWindows", v.CloseWindows(ctx))
	add("VentWindows", v.VentWindows(ctx))
	add("ChargePortClose", v.ChargePortClose(ctx))
	add("ChargePortOpen", v.ChargePortOpen(ctx))
	add("OpenTonneau", v.OpenTonneau(ctx))
	add("CloseTonneau", v.CloseTonneau(ctx))
	add("StopTonneau", v.StopTonneau(ctx))
	add("AddChargeSchedule", v.AddChargeSchedule(ctx, &carserver.ChargeSchedule{Id: 1700000000, Name: "Home", DaysOfWeek: 127,
		StartEnabled: true, StartTime: 60, EndEnabled: true, EndTime: 360, OneTime: true, Enabled: true, Latitude: 46.05, Longitude: 14.5}))
	add("RemoveChargeSchedule", v.RemoveChargeSchedule(ctx, 1700000000))
	add("BatchRemoveChargeSchedules", v.BatchRemoveChargeSchedules(ctx, true, false, true))
	add("AddPreconditionSchedule", v.AddPreconditionSchedule(ctx, &carserver.PreconditionSchedule{Id: 5, Name: "Work", DaysOfWeek: 31,
		PreconditionTime: 420, Enabled: true, Latitude: -1.5, Longitude: 2.25}))
	add("RemovePreconditionSchedule", v.RemovePreconditionSchedule(ctx, 5))
	add("BatchRemovePreconditionSchedules", v.BatchRemovePreconditionSchedules(ctx, false, true, false))
	add("ChangeChargeLimit", v.ChangeChargeLimit(ctx, 80))
	add("ChargeStart", v.ChargeStart(ctx))
	add("ChargeStop", v.ChargeStop(ctx))
	add("ChargeMaxRange", v.ChargeMaxRange(ctx))
	add("SetChargingAmps", v.SetChargingAmps(ctx, 16))
	add("SetChargingAmps0", v.SetChargingAmps(ctx, 0))
	add("ChargeStandardRange", v.ChargeStandardRange(ctx))
	add("OpenChargePort", v.OpenChargePort(ctx))
	add("CloseChargePort", v.CloseChargePort(ctx))
	for p := ChargingPolicyOff; p <= ChargingPolicyWeekdays; p++ {
		for o := ChargingPolicyOff; o <= ChargingPolicyWeekdays; o++ {
			add(fmt.Sprintf("ScheduleDeparture%d%d", p, o), v.ScheduleDeparture(ctx, 7*time.Hour, 5*time.Hour, p, o))
		}
	}
	add("ScheduleCharging", v.ScheduleCharging(ctx, true, 2*time.Hour))
	add("ScheduleChargingOff", v.ScheduleCharging(ctx, false, 0))
	add("ClearScheduledDeparture", v.ClearScheduledDeparture(ctx))
	add("SetLowPowerMode", v.SetLowPowerMode(ctx, true))
	add("SetKeepAccessoryPowerMode", v.SetKeepAccessoryPowerMode(ctx, true))
	for level := LevelOff; level <= LevelHigh; level++ {
		add(fmt.Sprintf("SetSeatCooler%d", level), v.SetSeatCooler(ctx, level, SeatFrontRight))
	}
	add("SetSeatCoolerLeft", v.SetSeatCooler(ctx, LevelLow, SeatFrontLeft))
	add("ClimateOn", v.ClimateOn(ctx))
	add("ClimateOff", v.ClimateOff(ctx))
	add("AutoSeatAndClimate", v.AutoSeatAndClimate(ctx, []SeatPosition{SeatFrontLeft, SeatThirdRowLeft, SeatFrontRight, SeatUnknown}, true))
	add("ChangeClimateTemp", v.ChangeClimateTemp(ctx, 21.5, 20))
	for seat := SeatUnknown; seat <= SeatThirdRowRight; seat++ {
		add(fmt.Sprintf("SetSeatHeater%d", seat), v.SetSeatHeater(ctx, map[SeatPosition]Level{seat: Level(int(seat) % 4)}))
	}
	add("SetSteeringWheelHeater", v.SetSteeringWheelHeater(ctx, true))
	add("SetPreconditioningMax", v.SetPreconditioningMax(ctx, true, false))
	add("SetBioweaponDefenseMode", v.SetBioweaponDefenseMode(ctx, true, true))
	add("SetCabinOverheatProtection", v.SetCabinOverheatProtection(ctx, true, true))
	add("SetCabinOverheatProtectionTemperature", v.SetCabinOverheatProtectionTemperature(ctx, LevelMed))
	add("SetClimateKeeperMode", v.SetClimateKeeperMode(ctx, ClimateKeeperModeDog, true))
	add("EnableValetMode", v.EnableValetMode(ctx, "1234"))
	add("DisableValetMode", v.DisableValetMode(ctx))
	add("ResetValetPin", v.ResetValetPin(ctx))
	add("ResetPIN", v.ResetPIN(ctx))
	add("ActivateSpeedLimit", v.ActivateSpeedLimit(ctx, "1234"))
	add("DeactivateSpeedLimit", v.DeactivateSpeedLimit(ctx, "1234"))
	add("ClearSpeedLimitPINAdminAction", v.ClearSpeedLimitPINAdminAction(ctx))
	add("SpeedLimitSetLimitMPH", v.SpeedLimitSetLimitMPH(ctx, 65.5))
	add("ClearSpeedLimitPIN", v.ClearSpeedLimitPIN(ctx, "1234"))
	add("SetSentryMode", v.SetSentryMode(ctx, true))
	add("SetSentryModeOff", v.SetSentryMode(ctx, false))
	add("SetGuestMode", v.SetGuestMode(ctx, true))
	add("ClearPINToDrive", v.ClearPINToDrive(ctx))
	add("TriggerHomelink", v.TriggerHomelink(ctx, 46.05, 14.5))
	add("AddKey", v.AddKey(ctx, testPublicKey(), true, vcsec.KeyFormFactor_KEY_FORM_FACTOR_CLOUD_KEY))
	add("AddKeyDriver", v.AddKey(ctx, testPublicKey(), false, vcsec.KeyFormFactor_KEY_FORM_FACTOR_NFC_CARD))
	add("RemoveKey", v.RemoveKey(ctx, testPublicKey()))
	add("KeySummary", second(v.KeySummary(ctx)))
	add("KeyInfoBySlot", second(v.KeyInfoBySlot(ctx, 3)))
	add("KeyInfoBySlot0", second(v.KeyInfoBySlot(ctx, 0)))
	add("Lock", v.Lock(ctx))
	add("Unlock", v.Unlock(ctx))
	add("SendAddKeyRequest", v.SendAddKeyRequest(ctx, testPublicKey(), true, vcsec.KeyFormFactor_KEY_FORM_FACTOR_CLOUD_KEY))
	add("SendAddKeyRequestWithRole", v.SendAddKeyRequestWithRole(ctx, testPublicKey(), keys.Role_ROLE_CHARGING_MANAGER, vcsec.KeyFormFactor_KEY_FORM_FACTOR_CLOUD_KEY))
	add("ParentalControlsActivate", v.ParentalControlsActivate(ctx, "1234"))
	add("ParentalControlsDeactivate", v.ParentalControlsDeactivate(ctx, "1234"))
	add("ParentalControlsEnableSetting", v.ParentalControlsEnableSetting(ctx, ParentalControlsSettingCurfew, true))
	add("ParentalControlsSetSpeedLimit", v.ParentalControlsSetSpeedLimit(ctx, 80))
	add("ParentalControlsClearPIN", v.ParentalControlsClearPIN(ctx))
	add("EraseGuestData", v.EraseGuestData(ctx))
}
