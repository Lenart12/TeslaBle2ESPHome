// Port of pkg/vehicle/vcsec.go: commands targeting the Vehicle Security Controller domain (VCSEC). VCSEC handles key
// management and most vehicle actuators, such as the trunk and door locks.

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

namespace {

const VCSEC_CommandStatus *GetCommandStatus(const vcsec::FromVCSECMessage &m) {
  return m.which_sub_message == VCSEC_FromVCSECMessage_commandStatus_tag ? &m.sub_message.commandStatus : nullptr;
}
const VCSEC_WhitelistOperation_status *GetWhitelistOperationStatus(const VCSEC_CommandStatus *status) {
  return status != nullptr && status->which_sub_message == VCSEC_CommandStatus_whitelistOperationStatus_tag
             ? &status->sub_message.whitelistOperationStatus
             : nullptr;
}

VCSECResult unmarshalVCSECResponse(const universal::RoutableMessage &message) {
  // Handle protocol-level errors
  if (error err = protocol::GetError(message))
    return {nullptr, err};

  auto fromVCSEC = std::make_unique<vcsec::FromVCSECMessage>();
  if (message.which_payload == 0)
    return {std::move(fromVCSEC), nullptr};
  if (message.which_payload != UniversalMessage_RoutableMessage_protobuf_message_as_bytes_tag)
    return {nullptr, protocol::NewError("payload missing from vehicle response", true, false)};

  // Handle application-layer errors
  if (error err = proto::Unmarshal(universal::GetProtobufMessageAsBytes(message), fromVCSEC.get()))
    return {nullptr, std::make_shared<protocol::CommandError>(errors::Wrap(err->String(), protocol::ErrBadResponse),
                                                              true, false)};
  if (fromVCSEC->which_sub_message == VCSEC_FromVCSECMessage_nominalError_tag)
    return {nullptr, std::make_shared<protocol::NominalError>(std::make_shared<protocol::NominalVCSECError>(
                         fromVCSEC->sub_message.nominalError))};
  if (const VCSEC_CommandStatus *status = GetCommandStatus(*fromVCSEC)) {
    switch (status->operationStatus) {
      case VCSEC_OperationStatus_E_OPERATIONSTATUS_OK:
        break;
      case VCSEC_OperationStatus_E_OPERATIONSTATUS_WAIT:
        return {nullptr, protocol::ErrBusy};
      case VCSEC_OperationStatus_E_OPERATIONSTATUS_ERROR: {
        const auto *whitelist = GetWhitelistOperationStatus(status);
        if (whitelist != nullptr && whitelist->whitelistOperationInformation !=
                                        VCSEC_WhitelistOperation_information_E_WHITELISTOPERATION_INFORMATION_NONE)
          return {nullptr, std::make_shared<protocol::KeychainError>(whitelist->whitelistOperationInformation)};
        if (status->which_sub_message != VCSEC_CommandStatus_signedMessageStatus_tag)
          return {nullptr, protocol::ErrUnknown};
        break;
      }
    }
  }
  return {std::move(fromVCSEC), nullptr};
}

std::pair<bool, error> isWhitelistOperationComplete(const vcsec::FromVCSECMessage &fromVCSEC) {
  if (const auto *opStatus = GetWhitelistOperationStatus(GetCommandStatus(fromVCSEC))) {
    const auto status = opStatus->whitelistOperationInformation;
    if (status == VCSEC_WhitelistOperation_information_E_WHITELISTOPERATION_INFORMATION_NONE)
      return {true, nullptr};
    // This code should be unreachable if VCSEC sends correctly formed messages (i.e., if the operation status is set to
    // error whenever code indicates a fault).
    return {true, std::make_shared<protocol::KeychainError>(status)};
  }
  return {false, nullptr};
}

/// VCSEC reports progress with command statuses, and ends with a message that has none.
std::pair<bool, error> isActionComplete(const vcsec::FromVCSECMessage &fromVCSEC) {
  return {GetCommandStatus(fromVCSEC) == nullptr, nullptr};
}

}  // namespace

/// Reads messages from VCSEC until one of them causes done to return true.
VCSECResult Vehicle::readUntil(const Context &ctx, protocol::Receiver *recv, isTerminalTest done) {
  while (true) {
    if (go::Select(this->dispatcher.get(), recv->Recv(), ctx.Done()) == 1)
      return {nullptr, std::make_shared<protocol::CommandError>(ctx.Err(), true, true)};
    const auto reply = recv->Recv().TryRecv();
    if (!reply.has_value())
      return {nullptr, protocol::ErrNotConnected};
    auto [fromVCSEC, err] = unmarshalVCSECResponse(*reply);
    if (err != nullptr)
      return {nullptr, err};
    if (auto [ok, doneErr] = done(*fromVCSEC); ok)
      return {std::move(fromVCSEC), doneErr};
  }
}

VCSECResult Vehicle::getVCSECResult(const Context &ctx, ByteView payload, AuthMethod auth, isTerminalTest done) {
  while (true) {
    VCSECResult result;
    {
      auto [recv, err] = this->getReceiver(ctx, protocol::DomainVCSEC, payload, auth);
      if (err == nullptr) {
        result = this->readUntil(ctx, recv.get(), done);
      } else {
        result.second = err;
      }
    }
    if (!protocol::ShouldRetry(result.second))
      return result;
    if (go::Select(this->dispatcher.get(), ctx.Done(), go::After(this->dispatcher->RetryInterval())) == 0)
      return {nullptr, ctx.Err()};
  }
}

VCSECResult Vehicle::getVCSECInfo(const Context &ctx, VCSEC_InformationRequestType requestType, uint32_t keySlot) {
  vcsec::UnsignedMessage payload;
  payload.which_sub_message = VCSEC_UnsignedMessage_InformationRequest_tag;
  auto &request = payload.sub_message.InformationRequest;
  request.informationRequestType = requestType;
  if (keySlot != slotNone) {
    request.which_key = VCSEC_InformationRequest_slot_tag;
    request.key.slot = keySlot;
  }
  auto [encodedPayload, err] = proto::Marshal(payload);
  if (err != nullptr)
    return {nullptr, err};
  return this->getVCSECResult(ctx, encodedPayload, AuthMethod::None,
                              [](const vcsec::FromVCSECMessage &) { return std::pair<bool, error>{true, nullptr}; });
}

error Vehicle::executeWhitelistOperation(const Context &ctx, ByteView payload) {
  return this->getVCSECResult(ctx, payload, this->authMethod, isWhitelistOperationComplete).second;
}

vcsec::UnsignedMessage addKeyPayload(ByteView publicKey, Keys_Role role, VCSEC_KeyFormFactor formFactor) {
  vcsec::UnsignedMessage payload;
  payload.which_sub_message = VCSEC_UnsignedMessage_WhitelistOperation_tag;
  auto &operation = payload.sub_message.WhitelistOperation;
  operation.which_sub_message = VCSEC_WhitelistOperation_addKeyToWhitelistAndAddPermissions_tag;
  auto &change = operation.sub_message.addKeyToWhitelistAndAddPermissions;
  change.has_key = true;
  proto::SetBytes(change.key.PublicKeyRaw, publicKey);
  change.keyRole = role;
  operation.has_metadataForKey = true;
  operation.metadataForKey.keyFormFactor = formFactor;
  return payload;
}

/// Sends an RKE action command to the vehicle. (RKE originally referred to "Remote Keyless Entry" but now refers more
/// generally to commands that can be sent by a keyfob).
error Vehicle::executeRKEAction(const Context &ctx, VCSEC_RKEAction_E action) {
  vcsec::UnsignedMessage payload;
  payload.which_sub_message = VCSEC_UnsignedMessage_RKEAction_tag;
  payload.sub_message.RKEAction = action;
  auto [encodedPayload, err] = proto::Marshal(payload);
  if (err != nullptr)
    return err;
  return this->getVCSECResult(ctx, encodedPayload, this->authMethod, isActionComplete).second;
}

/// Use Wakeup instead, which chooses the correct wake method based on available transport.
error Vehicle::wakeupRKE(const Context &ctx) {
  return this->executeRKEAction(ctx, VCSEC_RKEAction_E_RKE_ACTION_WAKE_VEHICLE);
}

error Vehicle::RemoteDrive(const Context &ctx) {
  return this->executeRKEAction(ctx, VCSEC_RKEAction_E_RKE_ACTION_REMOTE_DRIVE);
}

error Vehicle::AutoSecureVehicle(const Context &ctx) {
  return this->executeRKEAction(ctx, VCSEC_RKEAction_E_RKE_ACTION_AUTO_SECURE_VEHICLE);
}

error Vehicle::executeClosureAction(const Context &ctx, VCSEC_ClosureMoveType_E action, Closure closure) {
  // Not all actions are meaningful for all closures. Exported methods restrict combinations.
  vcsec::UnsignedMessage payload;
  payload.which_sub_message = VCSEC_UnsignedMessage_closureMoveRequest_tag;
  auto &request = payload.sub_message.closureMoveRequest;
  switch (closure) {
    case Closure::Trunk:
      request.rearTrunk = action;
      break;
    case Closure::Frunk:
      request.frontTrunk = action;
      break;
    case Closure::Tonneau:
      request.tonneau = action;
      break;
  }
  auto [encodedPayload, err] = proto::Marshal(payload);
  if (err != nullptr)
    return err;
  return this->getVCSECResult(ctx, encodedPayload, this->authMethod, isActionComplete).second;
}

}  // namespace tesla::vehicle
