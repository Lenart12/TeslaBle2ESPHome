// Port of pkg/vehicle/actions.go: commands that trigger physical vehicle actions.

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

error Vehicle::ActuateTrunk(const Context &ctx) {
  return this->executeClosureAction(ctx, VCSEC_ClosureMoveType_E_CLOSURE_MOVE_TYPE_MOVE, Closure::Trunk);
}

error Vehicle::OpenTrunk(const Context &ctx) {
  return this->executeClosureAction(ctx, VCSEC_ClosureMoveType_E_CLOSURE_MOVE_TYPE_MOVE, Closure::Trunk);
}

error Vehicle::CloseTrunk(const Context &ctx) {
  return this->executeClosureAction(ctx, VCSEC_ClosureMoveType_E_CLOSURE_MOVE_TYPE_CLOSE, Closure::Trunk);
}

error Vehicle::OpenFrunk(const Context &ctx) {
  return this->executeClosureAction(ctx, VCSEC_ClosureMoveType_E_CLOSURE_MOVE_TYPE_MOVE, Closure::Frunk);
}

error Vehicle::HonkHorn(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlHonkHornAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::FlashLights(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlFlashLightsAction);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChangeSunroofState(const Context &ctx, int32_t sunroofLevel) {
  TESLA_VEHICLE_ACTION(vehicleControlSunroofOpenCloseAction);
  request.which_sunroof_level = CarServer_VehicleControlSunroofOpenCloseAction_absolute_level_tag;
  request.sunroof_level.absolute_level = sunroofLevel;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::CloseWindows(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlWindowAction);
  request.which_action = CarServer_VehicleControlWindowAction_close_tag;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::VentWindows(const Context &ctx) {
  TESLA_VEHICLE_ACTION(vehicleControlWindowAction);
  request.which_action = CarServer_VehicleControlWindowAction_vent_tag;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChargePortClose(const Context &ctx) {
  TESLA_VEHICLE_ACTION(chargePortDoorClose);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChargePortOpen(const Context &ctx) {
  TESLA_VEHICLE_ACTION(chargePortDoorOpen);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::OpenTonneau(const Context &ctx) {
  return this->executeClosureAction(ctx, VCSEC_ClosureMoveType_E_CLOSURE_MOVE_TYPE_OPEN, Closure::Tonneau);
}

error Vehicle::CloseTonneau(const Context &ctx) {
  return this->executeClosureAction(ctx, VCSEC_ClosureMoveType_E_CLOSURE_MOVE_TYPE_CLOSE, Closure::Tonneau);
}

error Vehicle::StopTonneau(const Context &ctx) {
  return this->executeClosureAction(ctx, VCSEC_ClosureMoveType_E_CLOSURE_MOVE_TYPE_STOP, Closure::Tonneau);
}

}  // namespace tesla::vehicle
