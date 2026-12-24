// Port of pkg/vehicle/state.go

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

std::pair<std::optional<VCSEC_VehicleStatus>, error> Vehicle::BodyControllerState(const Context &ctx) {
  auto [reply, err] =
      this->getVCSECInfo(ctx, VCSEC_InformationRequestType_INFORMATION_REQUEST_TYPE_GET_STATUS, slotNone);
  if (err != nullptr || reply->which_sub_message != VCSEC_FromVCSECMessage_vehicleStatus_tag)
    return {std::nullopt, err};
  return {reply->sub_message.vehicleStatus, nullptr};
}

std::pair<std::shared_ptr<const carserver::VehicleData>, error> Vehicle::GetState(const Context &ctx,
                                                                                   StateCategory category) {
  TESLA_VEHICLE_ACTION(getVehicleData);
  switch (category) {
#define CATEGORY(name, field) \
  case StateCategory::name: \
    request.has_##field = true; \
    break
    CATEGORY(Charge, getChargeState);
    CATEGORY(Climate, getClimateState);
    CATEGORY(Drive, getDriveState);
    CATEGORY(Location, getLocationState);
    CATEGORY(Closures, getClosuresState);
    CATEGORY(ChargeSchedule, getChargeScheduleState);
    CATEGORY(PreconditioningSchedule, getPreconditioningScheduleState);
    CATEGORY(TirePressure, getTirePressureState);
    CATEGORY(Media, getMediaState);
    CATEGORY(MediaDetail, getMediaDetailState);
    CATEGORY(SoftwareUpdate, getSoftwareUpdateState);
    CATEGORY(ParentalControls, getParentalControlsState);
#undef CATEGORY
    default:
      return {nullptr, errors::New("unrecognized vehicle data category")};
  }
  auto [response, err] = this->getCarServerResponse(ctx, action);
  if (err != nullptr || response->which_response_msg != CarServer_Response_vehicleData_tag)
    return {nullptr, err};
  return {std::shared_ptr<const carserver::VehicleData>(response, &response->response_msg.vehicleData), nullptr};
}

}  // namespace tesla::vehicle
