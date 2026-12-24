// Port of pkg/vehicle/infotainment.go: helper functions for commands that terminate on infotainment, and misc. commands
// that don't fall cleanly into more specific categories.

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

std::pair<std::shared_ptr<carserver::Response>, error> Vehicle::getCarServerResponse(const Context &ctx,
                                                                                      const carserver::Action &action) {
  auto [encodedPayload, err] = proto::Marshal(action);
  if (err != nullptr)
    return {nullptr, err};
  auto [responsePayload, sendErr] =
      this->Send(ctx, protocol::DomainInfotainment, encodedPayload, this->authMethod);
  if (sendErr != nullptr)
    return {nullptr, sendErr};

  auto response = std::make_shared<carserver::Response>();  // over 2 KB, so never on the stack
  if (error parseErr = proto::Unmarshal(responsePayload, response.get()))
    return {nullptr, std::make_shared<protocol::CommandError>(
                         errors::Wrap("unable to parse vehicle response", parseErr), true, false)};

  if (response->has_actionStatus &&
      response->actionStatus.result == CarServer_OperationStatus_E_OPERATIONSTATUS_ERROR) {
    std::string description;
    const auto &status = response->actionStatus;
    if (status.has_result_reason && status.result_reason.which_reason == CarServer_ResultReason_plain_text_tag &&
        status.result_reason.reason.plain_text != nullptr)
      description = status.result_reason.reason.plain_text;
    if (description.empty())
      description = "unspecified error";
    return {nullptr, std::make_shared<protocol::NominalError>(
                         protocol::NewError("car could not execute command: " + description, false, false))};
  }
  return {std::move(response), nullptr};
}

error Vehicle::executeCarServerAction(const Context &ctx, const carserver::Action &action) {
  return this->getCarServerResponse(ctx, action).second;
}

error Vehicle::Ping(const Context &ctx) {
  TESLA_VEHICLE_ACTION(ping);
  request.ping_id = 1;  // Responses are disambiguated on the protocol layer
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::adjustVolume(const Context &ctx, int32_t delta) {
  // Only the sign of delta (positive or negative) matters, not the magnitude.
  TESLA_VEHICLE_ACTION(mediaUpdateVolume);
  request.which_media_volume = CarServer_MediaUpdateVolume_volume_delta_tag;
  request.media_volume.volume_delta = delta;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetVolume(const Context &ctx, float volume) {
  if (!(volume >= 0 && volume <= 10))
    return errors::New("invalid volume (should be in [0, 10])");
  TESLA_VEHICLE_ACTION(mediaUpdateVolume);
  request.which_media_volume = CarServer_MediaUpdateVolume_volume_absolute_float_tag;
  request.media_volume.volume_absolute_float = volume;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::MediaNextTrack(const Context &ctx) {
  TESLA_VEHICLE_ACTION(mediaNextTrack);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::MediaPreviousTrack(const Context &ctx) {
  TESLA_VEHICLE_ACTION(mediaPreviousTrack);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::MediaNextFavorite(const Context &ctx) {
  TESLA_VEHICLE_ACTION(mediaNextFavorite);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::MediaPreviousFavorite(const Context &ctx) {
  TESLA_VEHICLE_ACTION(mediaPreviousFavorite);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ToggleMediaPlayback(const Context &ctx) {
  TESLA_VEHICLE_ACTION(mediaPlayAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ScheduleSoftwareUpdate(const Context &ctx, go::Duration delay) {
  TESLA_VEHICLE_ACTION(vehicleControlScheduleSoftwareUpdateAction);
  request.offset_sec = delay / go::seconds(1);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::CancelSoftwareUpdate(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlCancelSoftwareUpdateAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::GetNearbyCharging(const Context &ctx) {
  TESLA_VEHICLE_ACTION(getNearbyChargingSites);
  request.include_meta_data = true;
  request.radius = 200;
  request.count = 10;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetVehicleName(const Context &ctx, const std::string &name) {
  TESLA_VEHICLE_ACTION(setVehicleNameAction);
  proto::SetString(request.vehicleName, name);
  return this->executeCarServerAction(ctx, action);
}

}  // namespace tesla::vehicle
