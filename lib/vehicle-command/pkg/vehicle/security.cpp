// Port of pkg/vehicle/security.go

#include <algorithm>

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

const error ErrInvalidPIN = errors::New("PIN codes must be four digits");

bool IsValidPIN(const std::string &pin) {
  return pin.size() == 4 && std::all_of(pin.begin(), pin.end(), [](char c) { return c >= '0' && c <= '9'; });
}

namespace {
bool isP256(ByteView publicKey) { return publicKey.size() == 65 && publicKey[0] == 0x04; }
}  // namespace

error Vehicle::SetValetMode(const Context &ctx, bool on, const std::string &valetPassword) {
  if (on && !IsValidPIN(valetPassword))
    return ErrInvalidPIN;
  TESLA_VEHICLE_ACTION(vehicleControlSetValetModeAction);
  request.on = on;
  proto::SetString(request.password, valetPassword);
  error err = this->executeCarServerAction(ctx, action);
  if (!on && err != nullptr && err->String().ends_with("already off"))
    return nullptr;
  return err;
}

error Vehicle::ResetValetPin(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlResetValetPinAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ResetPIN(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlResetPinToDriveAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ActivateSpeedLimit(const Context &ctx, const std::string &speedLimitPin) {
  TESLA_VEHICLE_ACTION(drivingSpeedLimitAction);
  request.activate = true;
  proto::SetString(request.pin, speedLimitPin);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::DeactivateSpeedLimit(const Context &ctx, const std::string &speedLimitPin) {
  TESLA_VEHICLE_ACTION(drivingSpeedLimitAction);
  request.activate = false;
  proto::SetString(request.pin, speedLimitPin);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ClearSpeedLimitPINAdminAction(const Context &ctx) {
  TESLA_VEHICLE_ACTION(drivingClearSpeedLimitPinAdminAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SpeedLimitSetLimitMPH(const Context &ctx, double speedLimitMPH) {
  TESLA_VEHICLE_ACTION(drivingSetSpeedLimitAction);
  request.limit_mph = speedLimitMPH;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ClearSpeedLimitPIN(const Context &ctx, const std::string &speedLimitPin) {
  TESLA_VEHICLE_ACTION(drivingClearSpeedLimitPinAction);
  proto::SetString(request.pin, speedLimitPin);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetSentryMode(const Context &ctx, bool state) {
  TESLA_VEHICLE_ACTION(vehicleControlSetSentryModeAction);
  request.on = state;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetGuestMode(const Context &ctx, bool enabled) {
  TESLA_VEHICLE_ACTION(guestModeAction);
  request.GuestModeActive = enabled;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ClearPINToDrive(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlResetPinToDriveAdminAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetPINToDrive(const Context &ctx, bool enabled, const std::string &pin) {
  return protocol::ErrRequiresEncryption;
}

error Vehicle::TriggerHomelink(const Context &ctx, float latitude, float longitude) {
  TESLA_VEHICLE_ACTION(vehicleControlTriggerHomelinkAction);
  request.has_location = true;
  request.location.latitude = latitude;
  request.location.longitude = longitude;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::AddKey(const Context &ctx, ByteView publicKey, bool isOwner, VCSEC_KeyFormFactor formFactor) {
  return this->AddKeyWithRole(ctx, publicKey, isOwner ? Keys_Role_ROLE_OWNER : Keys_Role_ROLE_DRIVER, formFactor);
}

error Vehicle::AddKeyWithRole(const Context &ctx, ByteView publicKey, Keys_Role role, VCSEC_KeyFormFactor formFactor) {
  if (!isP256(publicKey))
    return protocol::ErrInvalidPublicKey;
  auto [encodedPayload, err] = proto::Marshal(addKeyPayload(publicKey, role, formFactor));
  if (err != nullptr)
    return err;
  return this->executeWhitelistOperation(ctx, encodedPayload);
}

error Vehicle::RemoveKey(const Context &ctx, ByteView publicKey) {
  if (!isP256(publicKey))
    return protocol::ErrInvalidPublicKey;
  vcsec::UnsignedMessage payload;
  payload.which_sub_message = VCSEC_UnsignedMessage_WhitelistOperation_tag;
  auto &operation = payload.sub_message.WhitelistOperation;
  operation.which_sub_message = VCSEC_WhitelistOperation_removePublicKeyFromWhitelist_tag;
  proto::SetBytes(operation.sub_message.removePublicKeyFromWhitelist.PublicKeyRaw, publicKey);
  auto [encodedPayload, err] = proto::Marshal(payload);
  if (err != nullptr)
    return err;
  return this->executeWhitelistOperation(ctx, encodedPayload);
}

VCSECResult Vehicle::KeySummary(const Context &ctx) {
  return this->getVCSECInfo(ctx, VCSEC_InformationRequestType_INFORMATION_REQUEST_TYPE_GET_WHITELIST_INFO, slotNone);
}

VCSECResult Vehicle::KeyInfoBySlot(const Context &ctx, uint32_t slot) {
  return this->getVCSECInfo(ctx, VCSEC_InformationRequestType_INFORMATION_REQUEST_TYPE_GET_WHITELIST_ENTRY_INFO, slot);
}

error Vehicle::Lock(const Context &ctx) { return this->executeRKEAction(ctx, VCSEC_RKEAction_E_RKE_ACTION_LOCK); }

error Vehicle::Unlock(const Context &ctx) { return this->executeRKEAction(ctx, VCSEC_RKEAction_E_RKE_ACTION_UNLOCK); }

error Vehicle::SendAddKeyRequest(const Context &ctx, ByteView publicKey, bool isOwner,
                                 VCSEC_KeyFormFactor formFactor) {
  return this->SendAddKeyRequestWithRole(ctx, publicKey, isOwner ? Keys_Role_ROLE_OWNER : Keys_Role_ROLE_DRIVER,
                                         formFactor);
}

error Vehicle::SendAddKeyRequestWithRole(const Context &ctx, ByteView publicKey, Keys_Role role,
                                         VCSEC_KeyFormFactor formFactor) {
  if (!isP256(publicKey))
    return protocol::ErrInvalidPublicKey;
  auto [encodedPayload, err] = proto::Marshal(addKeyPayload(publicKey, role, formFactor));
  if (err != nullptr)
    return err;
  vcsec::ToVCSECMessage envelope;
  envelope.has_signedMessage = true;
  proto::SetBytes(envelope.signedMessage.protobufMessageAsBytes, encodedPayload);
  envelope.signedMessage.signatureType = VCSEC_SignatureType_SIGNATURE_TYPE_PRESENT_KEY;
  auto [encodedEnvelope, envelopeErr] = proto::Marshal(envelope);
  if (envelopeErr != nullptr)
    return envelopeErr;
  return this->conn->Send(ctx, encodedEnvelope);
}

error Vehicle::ParentalControlsActivate(const Context &ctx, const std::string &pin) {
  if (!IsValidPIN(pin))
    return ErrInvalidPIN;
  TESLA_VEHICLE_ACTION(parentalControlsAction);
  request.activate = true;
  proto::SetString(request.pin, pin);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ParentalControlsDeactivate(const Context &ctx, const std::string &pin) {
  if (!IsValidPIN(pin))
    return ErrInvalidPIN;
  TESLA_VEHICLE_ACTION(parentalControlsAction);
  request.activate = false;
  proto::SetString(request.pin, pin);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ParentalControlsEnableSetting(const Context &ctx, ParentalControlsSetting setting, bool enable) {
  TESLA_VEHICLE_ACTION(parentalControlsEnableSettingsAction);
  request.setting = setting;
  request.enable = enable;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ParentalControlsSetSpeedLimit(const Context &ctx, double limitMPH) {
  TESLA_VEHICLE_ACTION(parentalControlsSetSpeedLimitAction);
  request.limit_mph = limitMPH;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ParentalControlsClearPIN(const Context &ctx) {
  TESLA_VEHICLE_ACTION(parentalControlsClearPinAdminAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::EraseGuestData(const Context &ctx) {
  TESLA_VEHICLE_ACTION(eraseUserDataAction);
  return this->executeCarServerAction(ctx, action);
}

}  // namespace tesla::vehicle
