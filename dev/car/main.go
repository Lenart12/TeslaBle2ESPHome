// A car with a state that commands change, for trying the component by hand. Like lib/vehicle-command/test/upstream/car.go
// it uses Tesla's own code for the car's side, but it is friendly: no duplicates, no surprise restarts.
//
// Messages with a two-byte length come and go on stdin and stdout. Lines on file descriptor 3 control the car:
//
//	sleep | wake | {"charge_state": {"battery_level": 20}} | body {"userPresence": "VEHICLE_USER_PRESENCE_PRESENT"}
package main

import (
	"bufio"
	"crypto/rand"
	"encoding/binary"
	"encoding/hex"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"log"
	"os"
	"path/filepath"
	"slices"
	"strings"
	"sync"
	"time"

	"google.golang.org/protobuf/encoding/protojson"
	"google.golang.org/protobuf/proto"
	"google.golang.org/protobuf/reflect/protoreflect"

	"github.com/teslamotors/vehicle-command/internal/authentication"
	"github.com/teslamotors/vehicle-command/pkg/protocol"
	"github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/carserver"
	universal "github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/universalmessage"
	"github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/vcsec"
)

const (
	milesPerPercent = 2.53

	security     = universal.Domain_DOMAIN_VEHICLE_SECURITY
	infotainment = universal.Domain_DOMAIN_INFOTAINMENT
)

var (
	vin       = os.Getenv("VIN")
	dir       = os.Getenv("CAR_DIR") // where the keys are kept, so that the pairing survives a restart
	mutex     sync.Mutex
	paired    []string
	keys      = map[universal.Domain]authentication.ECDHPrivateKey{}
	verifiers = map[universal.Domain]*authentication.Verifier{}
	updated   = time.Now()
	battery   = 37.0
	inside    = 14.0
	body      = &vcsec.VehicleStatus{}
	state     = &carserver.VehicleData{}
)

const initialBody = `{"closureStatuses": {}, "vehicleLockState": "VEHICLELOCKSTATE_LOCKED",
	"vehicleSleepStatus": "VEHICLE_SLEEP_STATUS_AWAKE", "userPresence": "VEHICLE_USER_PRESENCE_NOT_PRESENT"}`

// Mostly what a real Model 3 sent in 2025, but parked, plugged in and with an invented place, schedules and media.
const initialState = `{
	"charge_state": {"charging_state": {"Stopped": {}}, "charge_enable_request": false, "charge_limit_soc": 80,
		"charge_current_request": 7, "charge_current_request_max": 16, "charger_pilot_current": 16,
		"conn_charge_cable": {"IEC": {}}, "charge_port_latch": {"Engaged": {}}, "fast_charger_present": false,
		"fast_charger_type": {"SNA": {}}, "charge_limit_reason": "ChargeLimitReasonNone", "charge_energy_added": 0,
		"charge_miles_added_rated": 0},
	"climate_state": {"outside_temp_celsius": 3.5, "driver_temp_setting": 21, "passenger_temp_setting": 21,
		"min_avail_temp_celsius": 15, "max_avail_temp_celsius": 28, "is_climate_on": false, "is_auto_conditioning_on": false,
		"is_preconditioning": false, "battery_heater": false, "seat_heater_left": 0, "seat_heater_right": 0,
		"seat_heater_rear_left": 0, "seat_heater_rear_center": 0, "seat_heater_rear_right": 0, "steering_wheel_heater": false,
		"climate_keeper_mode": {"Unknown": {}}, "defrost_mode": {"Off": {}},
		"cabin_overheat_protection": "CabinOverheatProtectionOn"},
	"drive_state": {"shift_state": {"P": {}}, "speed": 0, "odometer_in_hundredths_of_a_mile": 7900000,
		"active_route_traffic_minutes_delay": 0},
	"location_state": {"latitude": 46.05, "longitude": 14.5, "heading": 90, "homelink_nearby": true, "location_name": "Home"},
	"closures_state": {"window_open_driver_front": false, "window_open_passenger_front": false,
		"window_open_driver_rear": false, "window_open_passenger_rear": false, "valet_mode": false,
		"sentry_mode_state": {"Off": {}}},
	"charge_schedule_state": {"charge_schedules": [
		{"id": 1, "days_of_week": 127, "start_enabled": true, "start_time": 1320, "end_time": 360, "enabled": true}]},
	"preconditioning_schedule_state": {"precondition_schedules": [
		{"id": 1, "days_of_week": 62, "precondition_time": 480, "enabled": true},
		{"id": 2, "days_of_week": 2, "precondition_time": 930, "one_time": true}]},
	"tire_pressure_state": {"tpms_pressure_fl": 3.1, "tpms_pressure_fr": 3, "tpms_pressure_rl": 3.05, "tpms_pressure_rr": 3.05,
		"tpms_soft_warning_fl": false, "tpms_soft_warning_fr": false, "tpms_soft_warning_rl": false,
		"tpms_soft_warning_rr": false, "tpms_hard_warning_fl": false, "tpms_hard_warning_fr": false,
		"tpms_hard_warning_rl": false, "tpms_hard_warning_rr": false},
	"media_state": {"now_playing_title": "Track 1", "now_playing_artist": "The Simulators", "audio_volume": 1.3333334,
		"now_playing_source": "MediaSourceType_Spotify", "media_playback_status": "Playing"},
	"media_detail_state": {"now_playing_album": "Test Drive", "now_playing_station": "Test Drive", "a2dp_source_name": "Phone"},
	"software_update_state": {"status": {"Unknown": {}}, "version": " ", "download_perc": 0, "install_perc": 1},
	"parental_controls_state": {"parental_controls_active": false,
		"parental_controls_settings": {"speed_limit_enabled": true, "current_limit_mph": 85, "curfew_enabled": true}}
}`

func must[T any](v T, err error) T {
	if err != nil {
		log.Panic(err)
	}
	return v
}

// patch changes the fields that the JSON names.
func patch(message proto.Message, format string, args ...any) error {
	text := fmt.Appendf(nil, format, args...)
	change := message.ProtoReflect().New().Interface()
	if err := protojson.Unmarshal(text, change); err != nil {
		return err
	}
	var names map[string]any
	must(0, json.Unmarshal(text, &names))
	clearNamed(message.ProtoReflect(), names)
	proto.Merge(message, change)
	return nil
}

// clearNamed clears the plain fields that the JSON names, because Merge skips those that change to zero.
func clearNamed(message protoreflect.Message, names map[string]any) {
	for name, value := range names {
		fields := message.Descriptor().Fields()
		field := fields.ByJSONName(name)
		if field == nil {
			field = fields.ByTextName(name)
		}
		if inner, ok := value.(map[string]any); ok && field.Message() != nil && message.Has(field) {
			clearNamed(message.Mutable(field).Message(), inner)
		} else if field.Message() == nil && !field.IsList() && !field.HasPresence() {
			message.Clear(field)
		}
	}
}

func set(format string, args ...any) { must(0, patch(state, format, args...)) }

func quote(s string) string { return string(must(json.Marshal(s))) }

// simulate brings what changes on its own up to date.
func simulate() {
	minutes := time.Since(updated).Minutes()
	updated = time.Now()
	charge, climate := state.ChargeState, state.ClimateState
	limit, amps := float64(charge.GetChargeLimitSoc()), min(charge.GetChargeCurrentRequest(), charge.GetChargeCurrentRequestMax())
	plugged := charge.GetConnChargeCable().GetSNA() == nil
	status, power := "Stopped", 0.0
	switch {
	case !plugged:
		status = "Disconnected"
	case battery >= limit:
		status = "Complete"
	case charge.GetChargeEnableRequest():
		status = "Charging"
		power = float64(amps) * 230 * 3 / 1000
	}
	phases := 3
	if status != "Charging" {
		amps, phases = 0, 0
	}
	added := power * minutes / 60 / 75 * 100 // of a 75 kWh battery
	battery = min(battery+added, 100)
	left := 0.0
	if power > 0 {
		left = max(limit-battery, 0) / 100 * 75 / power * 60
	}
	set(`{"charge_state": {"charging_state": {%q: {}}, "battery_level": %d, "usable_battery_level": %d, "battery_range": %f,
		"charger_power": %d, "charger_actual_current": %d, "charger_voltage": %d, "charge_rate_mph": %d,
		"minutes_to_charge_limit": %d, "charge_energy_added": %f, "charge_miles_added_rated": %f, "charger_phases": %d, "timestamp": %q}}`,
		status, int(battery), int(battery), battery*milesPerPercent, int(power+0.5), amps, map[bool]int{true: 230, false: 2}[plugged],
		int(power*4), int(left+0.5), charge.GetChargeEnergyAdded()+float32(added*0.75),
		charge.GetChargeMilesAddedRated()+float32(added*milesPerPercent), phases, time.Now().UTC().Format(time.RFC3339))

	target := float64(climate.GetOutsideTempCelsius())
	if climate.GetIsAutoConditioningOn() {
		target = float64(climate.GetDriverTempSetting())
	}
	inside += (target - inside) * min(minutes/3, 1)
	set(`{"climate_state": {"inside_temp_celsius": %f}}`, inside)
}

func onSecurity(action *vcsec.UnsignedMessage) string {
	if move := action.GetClosureMoveRequest(); move != nil {
		turn := func(now vcsec.ClosureState_E, how vcsec.ClosureMoveType_E) vcsec.ClosureState_E {
			open := now == vcsec.ClosureState_E_CLOSURESTATE_OPEN
			switch how {
			case vcsec.ClosureMoveType_E_CLOSURE_MOVE_TYPE_MOVE:
				open = !open
			case vcsec.ClosureMoveType_E_CLOSURE_MOVE_TYPE_OPEN:
				open = true
			case vcsec.ClosureMoveType_E_CLOSURE_MOVE_TYPE_CLOSE:
				open = false
			}
			if open {
				return vcsec.ClosureState_E_CLOSURESTATE_OPEN
			}
			return vcsec.ClosureState_E_CLOSURESTATE_CLOSED
		}
		c := body.ClosureStatuses
		c.RearTrunk = turn(c.RearTrunk, move.RearTrunk)
		if move.FrontTrunk != vcsec.ClosureMoveType_E_CLOSURE_MOVE_TYPE_NONE { // it can only be closed by hand
			c.FrontTrunk = vcsec.ClosureState_E_CLOSURESTATE_OPEN
		}
		c.ChargePort = turn(c.ChargePort, move.ChargePort)
		return "move " + move.String()
	}
	switch action.GetRKEAction() {
	case vcsec.RKEAction_E_RKE_ACTION_LOCK:
		body.VehicleLockState = vcsec.VehicleLockState_E_VEHICLELOCKSTATE_LOCKED
	case vcsec.RKEAction_E_RKE_ACTION_UNLOCK:
		body.VehicleLockState = vcsec.VehicleLockState_E_VEHICLELOCKSTATE_UNLOCKED
	case vcsec.RKEAction_E_RKE_ACTION_WAKE_VEHICLE:
		body.VehicleSleepStatus = vcsec.VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE
	}
	return action.GetRKEAction().String()
}

func onInfotainment(action *carserver.VehicleAction) (string, *carserver.VehicleData) {
	if request := action.GetGetVehicleData(); request != nil {
		data, names := &carserver.VehicleData{}, []string{}
		fields := data.ProtoReflect().Descriptor().Fields()
		request.ProtoReflect().Range(func(field protoreflect.FieldDescriptor, _ protoreflect.Value) bool {
			name := strings.ToLower(strings.TrimPrefix(string(field.Name()), "get"))
			for i := range fields.Len() {
				if strings.ReplaceAll(string(fields.Get(i).Name()), "_", "") == name {
					data.ProtoReflect().Set(fields.Get(i), state.ProtoReflect().Get(fields.Get(i)))
					names = append(names, string(fields.Get(i).Name()))
				}
			}
			return true
		})
		return "read " + strings.Join(names, ", "), data
	}
	switch a := action.GetVehicleActionMsg().(type) {
	case *carserver.VehicleAction_ChargingStartStopAction:
		set(`{"charge_state": {"charge_enable_request": %t}}`, a.ChargingStartStopAction.GetStop() == nil)
	case *carserver.VehicleAction_ChargingSetLimitAction:
		set(`{"charge_state": {"charge_limit_soc": %d}}`, a.ChargingSetLimitAction.Percent)
	case *carserver.VehicleAction_SetChargingAmpsAction:
		set(`{"charge_state": {"charge_current_request": %d}}`, a.SetChargingAmpsAction.ChargingAmps)
	case *carserver.VehicleAction_ChargePortDoorOpen:
		body.ClosureStatuses.ChargePort = vcsec.ClosureState_E_CLOSURESTATE_OPEN
	case *carserver.VehicleAction_ChargePortDoorClose:
		body.ClosureStatuses.ChargePort = vcsec.ClosureState_E_CLOSURESTATE_CLOSED
	case *carserver.VehicleAction_HvacAutoAction:
		on := a.HvacAutoAction.PowerOn
		set(`{"climate_state": {"is_climate_on": %t, "is_auto_conditioning_on": %t}}`, on, on)
	case *carserver.VehicleAction_HvacTemperatureAdjustmentAction:
		set(`{"climate_state": {"driver_temp_setting": %f, "passenger_temp_setting": %f}}`,
			a.HvacTemperatureAdjustmentAction.DriverTempCelsius, a.HvacTemperatureAdjustmentAction.PassengerTempCelsius)
	case *carserver.VehicleAction_HvacClimateKeeperAction:
		mode := []string{"Off", "On", "Dog", "Party"}[a.HvacClimateKeeperAction.ClimateKeeperAction]
		set(`{"climate_state": {"climate_keeper_mode": {%q: {}}, "is_climate_on": %t, "is_auto_conditioning_on": %t}}`, mode,
			mode != "Off", mode != "Off")
	case *carserver.VehicleAction_HvacSetPreconditioningMaxAction:
		set(`{"climate_state": {"defrost_mode": {%q: {}}}}`, map[bool]string{true: "Max", false: "Off"}[a.HvacSetPreconditioningMaxAction.On])
	case *carserver.VehicleAction_HvacSteeringWheelHeaterAction:
		set(`{"climate_state": {"steering_wheel_heater": %t}}`, a.HvacSteeringWheelHeaterAction.PowerOn)
	case *carserver.VehicleAction_SetCabinOverheatProtectionAction:
		mode := "Off"
		if a.SetCabinOverheatProtectionAction.On {
			mode = "On"
		}
		set(`{"climate_state": {"cabin_overheat_protection": "CabinOverheatProtection%s"}}`, mode)
	case *carserver.VehicleAction_HvacSeatHeaterActions:
		for _, seat := range a.HvacSeatHeaterActions.HvacSeatHeaterAction {
			level, name := 0, ""
			switch seat.SeatHeaterLevel.(type) {
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_SEAT_HEATER_LOW:
				level = 1
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_SEAT_HEATER_MED:
				level = 2
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_SEAT_HEATER_HIGH:
				level = 3
			}
			switch seat.SeatPosition.(type) {
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_CAR_SEAT_FRONT_LEFT:
				name = "left"
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_CAR_SEAT_FRONT_RIGHT:
				name = "right"
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_CAR_SEAT_REAR_LEFT:
				name = "rear_left"
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_CAR_SEAT_REAR_CENTER:
				name = "rear_center"
			case *carserver.HvacSeatHeaterActions_HvacSeatHeaterAction_CAR_SEAT_REAR_RIGHT:
				name = "rear_right"
			default:
				continue
			}
			set(`{"climate_state": {"seat_heater_%s": %d}}`, name, level)
		}
	case *carserver.VehicleAction_VehicleControlWindowAction:
		open := a.VehicleControlWindowAction.GetVent() != nil
		set(`{"closures_state": {"window_open_driver_front": %t, "window_open_passenger_front": %t,
			"window_open_driver_rear": %t, "window_open_passenger_rear": %t}}`, open, open, open, open)
	case *carserver.VehicleAction_VehicleControlSetSentryModeAction:
		set(`{"closures_state": {"sentry_mode_state": {%q: {}}}}`, map[bool]string{true: "Armed", false: "Off"}[a.VehicleControlSetSentryModeAction.On])
	case *carserver.VehicleAction_MediaPlayAction:
		playing := state.MediaState.GetMediaPlaybackStatus() == carserver.MediaPlaybackStatus_Playing
		set(`{"media_state": {"media_playback_status": %q}}`, map[bool]string{true: "Paused", false: "Playing"}[playing])
	case *carserver.VehicleAction_MediaNextTrack, *carserver.VehicleAction_MediaPreviousTrack:
		track, step := 1, 1
		fmt.Sscanf(state.MediaState.GetNowPlayingTitle(), "Track %d", &track)
		if action.GetMediaPreviousTrack() != nil {
			step = -1
		}
		set(`{"media_state": {"now_playing_title": %s}}`, quote(fmt.Sprintf("Track %d", max(track+step, 1))))
	case *carserver.VehicleAction_VehicleControlScheduleSoftwareUpdateAction:
		set(`{"software_update_state": {"status": {"Installing": {}}, "install_perc": 10}}`)
	case *carserver.VehicleAction_VehicleControlCancelSoftwareUpdateAction:
		set(`{"software_update_state": {"status": {"Available": {}}, "install_perc": 0}}`)
	}
	return action.String(), nil
}

func write(message proto.Message) {
	data := must(proto.Marshal(message))
	must(os.Stdout.Write(append(binary.BigEndian.AppendUint16(nil, uint16(len(data))), data...)))
}

func handle(data []byte) {
	var envelope vcsec.ToVCSECMessage
	if proto.Unmarshal(data, &envelope) == nil &&
		envelope.GetSignedMessage().GetSignatureType() == vcsec.SignatureType_SIGNATURE_TYPE_PRESENT_KEY {
		var message vcsec.UnsignedMessage
		must(0, proto.Unmarshal(envelope.SignedMessage.ProtobufMessageAsBytes, &message))
		permission := message.GetWhitelistOperation().GetAddKeyToWhitelistAndAddPermissions()
		key := hex.EncodeToString(permission.GetKey().GetPublicKeyRaw())
		if !slices.Contains(paired, key) {
			paired = append(paired, key)
			must(0, os.WriteFile(filepath.Join(dir, "paired.txt"), []byte(strings.Join(paired, "\n")), 0o600))
		}
		log.Printf("paired a key as %s, as if a key card had been tapped", permission.GetKeyRole())
		return
	}
	var request universal.RoutableMessage
	if err := proto.Unmarshal(data, &request); err != nil {
		log.Printf("ignored an invalid message: %s", err)
		return
	}
	domain := request.GetToDestination().GetDomain()
	reply := &universal.RoutableMessage{ToDestination: request.FromDestination, FromDestination: request.ToDestination,
		RequestUuid: request.Uuid}
	refuse := func(fault universal.MessageFault_E) {
		log.Printf("refused: %s", fault)
		reply.SignedMessageStatus = &universal.MessageStatus{
			OperationStatus: universal.OperationStatus_E_OPERATIONSTATUS_ERROR, SignedMessageFault: fault}
		write(reply)
	}
	if keys[domain] == nil || domain == infotainment && body.VehicleSleepStatus == vcsec.VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_ASLEEP {
		return // nobody answers
	}
	if info := request.GetSessionInfoRequest(); info != nil {
		if !slices.Contains(paired, hex.EncodeToString(info.PublicKey)) {
			refuse(universal.MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID)
			return
		}
		verifiers[domain] = must(authentication.NewVerifier(keys[domain], []byte(vin), domain, info.PublicKey))
		must(0, verifiers[domain].SetSessionInfo(request.Uuid, reply))
		log.Printf("new session for %s", domain)
		write(reply)
		return
	}
	if request.GetSignatureData() == nil { // the state of the body is public
		reply.Payload = &universal.RoutableMessage_ProtobufMessageAsBytes{ProtobufMessageAsBytes: must(proto.Marshal(
			&vcsec.FromVCSECMessage{SubMessage: &vcsec.FromVCSECMessage_VehicleStatus{VehicleStatus: body}}))}
		write(reply)
		return
	}
	verifier := verifiers[domain]
	if verifier == nil {
		refuse(universal.MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID)
		return
	}
	plaintext, err := verifier.Verify(&request)
	var invalid *authentication.InvalidSignatureError
	if errors.As(err, &invalid) {
		must(0, verifier.SetSessionInfo(request.Uuid, reply))
		refuse(invalid.Code)
		return
	} else if err != nil {
		log.Printf("ignored a message: %s", err)
		return
	}
	send := func(counter uint32, payload proto.Message) {
		r := proto.Clone(reply).(*universal.RoutableMessage)
		r.Payload = &universal.RoutableMessage_ProtobufMessageAsBytes{ProtobufMessageAsBytes: must(proto.Marshal(payload))}
		must(0, verifier.Encrypt(r, authentication.RequestID(&request), counter))
		write(r)
	}
	if domain == security {
		var action vcsec.UnsignedMessage
		must(0, proto.Unmarshal(plaintext, &action))
		log.Print("COMMAND ", onSecurity(&action))
		send(1, &vcsec.FromVCSECMessage{SubMessage: &vcsec.FromVCSECMessage_CommandStatus{CommandStatus: &vcsec.CommandStatus{}}})
		send(2, &vcsec.FromVCSECMessage{})
		return
	}
	var action carserver.Action
	must(0, proto.Unmarshal(plaintext, &action))
	simulate()
	what, vehicleData := onInfotainment(action.GetVehicleAction())
	response := &carserver.Response{ActionStatus: &carserver.ActionStatus{}}
	if vehicleData != nil {
		log.Print(what)
		response.ResponseMsg = &carserver.Response_VehicleData{VehicleData: vehicleData}
	} else {
		log.Print("COMMAND ", what)
	}
	send(1, response)
}

func control() {
	for lines := bufio.NewScanner(os.NewFile(3, "control")); lines.Scan(); {
		line := strings.TrimSpace(lines.Text())
		mutex.Lock()
		var err error
		if change, ok := strings.CutPrefix(line, "body "); ok {
			err = patch(body, "%s", change)
		} else if line == "sleep" {
			err = patch(body, `{"vehicleSleepStatus": "VEHICLE_SLEEP_STATUS_ASLEEP"}`)
		} else if line == "wake" {
			err = patch(body, `{"vehicleSleepStatus": "VEHICLE_SLEEP_STATUS_AWAKE"}`)
		} else if err = patch(state, "%s", line); err == nil && strings.Contains(line, "battery_level") {
			battery = float64(state.ChargeState.GetBatteryLevel())
		}
		log.Printf("control %s: %v", line, err)
		mutex.Unlock()
	}
}

func main() {
	log.SetFlags(log.Ltime | log.Lmicroseconds)
	log.SetPrefix("car  ")
	for domain, name := range map[universal.Domain]string{security: "body.pem", infotainment: "infotainment.pem"} {
		file := filepath.Join(dir, name)
		if _, err := os.Stat(file); err != nil {
			must(0, protocol.SavePrivateKey(must(authentication.NewECDHPrivateKey(rand.Reader)), file))
		}
		keys[domain] = must(protocol.LoadPrivateKey(file))
	}
	if known, err := os.ReadFile(filepath.Join(dir, "paired.txt")); err == nil {
		paired = strings.Fields(string(known))
	}
	must(0, patch(body, initialBody))
	must(0, patch(state, initialState))
	go control()
	for {
		var size uint16
		if binary.Read(os.Stdin, binary.BigEndian, &size) != nil {
			return
		}
		data := make([]byte, size)
		must(io.ReadFull(os.Stdin, data))
		mutex.Lock()
		handle(data)
		mutex.Unlock()
	}
}
