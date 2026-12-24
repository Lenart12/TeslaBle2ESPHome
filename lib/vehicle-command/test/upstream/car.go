// A simulated car that uses Tesla's own code for the car's side of the protocol. It reads and writes messages with a
// two-byte length on stdin and stdout, like BLE does. See generate.sh.
package main

import (
	"encoding/binary"
	"errors"
	"io"
	"os"

	"crypto/rand"

	"google.golang.org/protobuf/proto"

	"github.com/teslamotors/vehicle-command/internal/authentication"
	"github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/carserver"
	universal "github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/universalmessage"
	"github.com/teslamotors/vehicle-command/pkg/protocol/protobuf/vcsec"
)

const vin = "5YJ30123456789ABC"

func must[T any](v T, err error) T {
	if err != nil {
		panic(err)
	}
	return v
}

func write(message proto.Message) {
	data := must(proto.Marshal(message))
	must(os.Stdout.Write(append(binary.BigEndian.AppendUint16(nil, uint16(len(data))), data...)))
}

func main() {
	keys := map[universal.Domain]authentication.ECDHPrivateKey{}
	verifiers := map[universal.Domain]*authentication.Verifier{}
	commands := 0
	asleep := false
	paired := os.Getenv("UNPAIRED") == ""
	for {
		var size uint16
		if binary.Read(os.Stdin, binary.BigEndian, &size) != nil {
			return
		}
		data := make([]byte, size)
		must(io.ReadFull(os.Stdin, data))
		if !paired {
			var envelope vcsec.ToVCSECMessage
			if proto.Unmarshal(data, &envelope) == nil && envelope.GetSignedMessage().GetSignatureType() == vcsec.SignatureType_SIGNATURE_TYPE_PRESENT_KEY {
				paired = true
				continue
			}
		}
		var request universal.RoutableMessage
		if err := proto.Unmarshal(data, &request); err != nil {
			panic(err)
		}
		domain := request.GetToDestination().GetDomain()
		reply := func() *universal.RoutableMessage {
			return &universal.RoutableMessage{ToDestination: request.FromDestination, FromDestination: request.ToDestination,
				RequestUuid: request.Uuid}
		}
		if asleep && domain == universal.Domain_DOMAIN_INFOTAINMENT {
			continue
		}
		if request.GetSignatureData() == nil && request.GetSessionInfoRequest() == nil {
			status := &vcsec.VehicleStatus{VehicleLockState: vcsec.VehicleLockState_E_VEHICLELOCKSTATE_LOCKED,
				VehicleSleepStatus: vcsec.VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE}
			if asleep {
				status.VehicleSleepStatus = vcsec.VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_ASLEEP
			}
			r := reply()
			r.Payload = &universal.RoutableMessage_ProtobufMessageAsBytes{ProtobufMessageAsBytes: must(proto.Marshal(
				&vcsec.FromVCSECMessage{SubMessage: &vcsec.FromVCSECMessage_VehicleStatus{VehicleStatus: status}}))}
			write(r)
			continue
		}
		if info := request.GetSessionInfoRequest(); info != nil {
			if !paired {
				r := reply()
				r.SignedMessageStatus = &universal.MessageStatus{OperationStatus: universal.OperationStatus_E_OPERATIONSTATUS_ERROR,
					SignedMessageFault: universal.MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID}
				write(r)
				continue
			}
			if keys[domain] == nil {
				keys[domain] = must(authentication.NewECDHPrivateKey(rand.Reader))
			}
			verifiers[domain] = must(authentication.NewVerifier(keys[domain], []byte(vin), domain, info.PublicKey))
			r := reply()
			if err := verifiers[domain].SetSessionInfo(request.Uuid, r); err != nil {
				panic(err)
			}
			write(r)
			continue
		}
		commands++
		verifier := verifiers[domain]
		if commands == 2 { // The car restarts: the client has to resync
			verifiers[domain] = must(authentication.NewVerifier(keys[domain], []byte(vin), domain,
				request.GetSignatureData().GetSignerIdentity().GetPublicKey()))
			verifier = verifiers[domain]
		}
		plaintext, err := verifier.Verify(&request)
		var invalid *authentication.InvalidSignatureError
		if errors.As(err, &invalid) {
			r := reply()
			if err := verifier.SetSessionInfo(request.Uuid, r); err != nil {
				panic(err)
			}
			r.SignedMessageStatus = &universal.MessageStatus{OperationStatus: universal.OperationStatus_E_OPERATIONSTATUS_ERROR,
				SignedMessageFault: invalid.Code}
			write(r)
			continue
		} else if err != nil {
			panic(err)
		}
		send := func(counter uint32, payload proto.Message) {
			r := reply()
			r.Payload = &universal.RoutableMessage_ProtobufMessageAsBytes{ProtobufMessageAsBytes: must(proto.Marshal(payload))}
			if err := verifier.Encrypt(r, authentication.RequestID(&request), counter); err != nil {
				panic(err)
			}
			write(r)
			write(r) // a duplicate, which the client has to drop
		}
		if domain == universal.Domain_DOMAIN_VEHICLE_SECURITY {
			var action vcsec.UnsignedMessage
			if err := proto.Unmarshal(plaintext, &action); err != nil {
				panic(err)
			}
			switch action.GetRKEAction() {
			case vcsec.RKEAction_E_RKE_ACTION_AUTO_SECURE_VEHICLE: // stands for falling asleep here
				asleep = true
			case vcsec.RKEAction_E_RKE_ACTION_WAKE_VEHICLE:
				asleep = false
			}
			send(1, &vcsec.FromVCSECMessage{SubMessage: &vcsec.FromVCSECMessage_CommandStatus{CommandStatus: &vcsec.CommandStatus{}}})
			send(2, &vcsec.FromVCSECMessage{})
			continue
		}
		var action carserver.Action
		if err := proto.Unmarshal(plaintext, &action); err != nil {
			panic(err)
		}
		if name := action.GetVehicleAction().GetSetVehicleNameAction(); name != nil {
			send(1, &carserver.Response{ActionStatus: &carserver.ActionStatus{
				Result:       carserver.OperationStatus_E_OPERATIONSTATUS_ERROR,
				ResultReason: &carserver.ResultReason{Reason: &carserver.ResultReason_PlainText{PlainText: "no " + name.VehicleName}},
			}})
			continue
		}
		send(1, &carserver.Response{ActionStatus: &carserver.ActionStatus{},
			ResponseMsg: &carserver.Response_VehicleData{VehicleData: &carserver.VehicleData{
				ChargeState: &carserver.ChargeState{
					ChargingState:        &carserver.ChargeState_ChargingState{Type: &carserver.ChargeState_ChargingState_Charging{}},
					OptionalBatteryLevel: &carserver.ChargeState_BatteryLevel{BatteryLevel: 77},
				}}}})
	}
}
