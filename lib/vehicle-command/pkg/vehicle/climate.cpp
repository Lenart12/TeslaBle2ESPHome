// Port of pkg/vehicle/climate.go

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

error Vehicle::SetSeatCooler(const Context &ctx, Level level, SeatPosition seat) {
  TESLA_VEHICLE_ACTION(hvacSeatCoolerActions);
  auto &cooler = proto::Append(request.hvacSeatCoolerAction, request.hvacSeatCoolerAction_count);
  // The protobuf index starts at 0 for unknown, we want to start with 0 for off
  cooler.seat_cooler_level = CarServer_HvacSeatCoolerActions_HvacSeatCoolerLevel_E(int(level) + 1);
  switch (seat) {
    case SeatPosition::FrontLeft:
      cooler.seat_position =
          CarServer_HvacSeatCoolerActions_HvacSeatCoolerPosition_E_HvacSeatCoolerPosition_FrontLeft;
      break;
    case SeatPosition::FrontRight:
      cooler.seat_position =
          CarServer_HvacSeatCoolerActions_HvacSeatCoolerPosition_E_HvacSeatCoolerPosition_FrontRight;
      break;
    default:
      return errors::New("invalid seat position");
  }
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ClimateOn(const Context &ctx) {
  TESLA_VEHICLE_ACTION(hvacAutoAction);
  request.power_on = true;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ClimateOff(const Context &ctx) {
  TESLA_VEHICLE_ACTION(hvacAutoAction);
  request.power_on = false;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::AutoSeatAndClimate(const Context &ctx, const std::vector<SeatPosition> &positions, bool enabled) {
  TESLA_VEHICLE_ACTION(autoSeatClimateAction);
  for (const SeatPosition pos : positions) {
    if (pos != SeatPosition::Unknown && pos != SeatPosition::FrontLeft && pos != SeatPosition::FrontRight)
      continue;
    auto &seat = proto::Append(request.carseat, request.carseat_count);
    seat.on = enabled;
    seat.seat_position =
        pos == SeatPosition::FrontLeft
            ? CarServer_AutoSeatClimateAction_AutoSeatPosition_E_AutoSeatPosition_FrontLeft
        : pos == SeatPosition::FrontRight
            ? CarServer_AutoSeatClimateAction_AutoSeatPosition_E_AutoSeatPosition_FrontRight
            : CarServer_AutoSeatClimateAction_AutoSeatPosition_E_AutoSeatPosition_Unknown;
  }
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChangeClimateTemp(const Context &ctx, float driverCelsius, float passengerCelsius) {
  TESLA_VEHICLE_ACTION(hvacTemperatureAdjustmentAction);
  request.driver_temp_celsius = driverCelsius;
  request.passenger_temp_celsius = passengerCelsius;
  request.has_level = true;
  request.level.which_type = CarServer_HvacTemperatureAdjustmentAction_Temperature_TEMP_MAX_tag;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetSeatHeater(const Context &ctx, const std::map<SeatPosition, Level> &levels) {
  TESLA_VEHICLE_ACTION(hvacSeatHeaterActions);
#define TAG(name) CarServer_HvacSeatHeaterActions_HvacSeatHeaterAction_##name##_tag
  static constexpr pb_size_t LEVELS[] = {TAG(SEAT_HEATER_OFF), TAG(SEAT_HEATER_LOW), TAG(SEAT_HEATER_MED),
                                         TAG(SEAT_HEATER_HIGH)};
  // In the order of SeatPosition
  static constexpr pb_size_t SEATS[] = {
      TAG(CAR_SEAT_UNKNOWN),        TAG(CAR_SEAT_FRONT_LEFT),  TAG(CAR_SEAT_FRONT_RIGHT),
      TAG(CAR_SEAT_REAR_LEFT),      TAG(CAR_SEAT_REAR_LEFT_BACK), TAG(CAR_SEAT_REAR_CENTER),
      TAG(CAR_SEAT_REAR_RIGHT),     TAG(CAR_SEAT_REAR_RIGHT_BACK), TAG(CAR_SEAT_THIRD_ROW_LEFT),
      TAG(CAR_SEAT_THIRD_ROW_RIGHT)};
#undef TAG
  for (const auto &[position, level] : levels) {
    auto &heater = proto::Append(request.hvacSeatHeaterAction, request.hvacSeatHeaterAction_count);
    heater.which_seat_heater_level = LEVELS[size_t(level)];
    heater.which_seat_position = SEATS[size_t(position)];
  }
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetSteeringWheelHeater(const Context &ctx, bool enabled) {
  TESLA_VEHICLE_ACTION(hvacSteeringWheelHeaterAction);
  request.power_on = enabled;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetPreconditioningMax(const Context &ctx, bool enabled, bool manualOverride) {
  TESLA_VEHICLE_ACTION(hvacSetPreconditioningMaxAction);
  request.on = enabled;
  request.manual_override = manualOverride;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetBioweaponDefenseMode(const Context &ctx, bool enabled, bool manualOverride) {
  TESLA_VEHICLE_ACTION(hvacBioweaponModeAction);
  request.on = enabled;
  request.manual_override = manualOverride;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetCabinOverheatProtection(const Context &ctx, bool enabled, bool fanOnly) {
  TESLA_VEHICLE_ACTION(setCabinOverheatProtectionAction);
  request.on = enabled;
  request.fan_only = fanOnly;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetCabinOverheatProtectionTemperature(const Context &ctx, Level level) {
  TESLA_VEHICLE_ACTION(setCopTempAction);
  request.copActivationTemp = CarServer_ClimateState_CopActivationTemp(level);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetClimateKeeperMode(const Context &ctx, ClimateKeeperMode mode, bool override_) {
  TESLA_VEHICLE_ACTION(hvacClimateKeeperAction);
  request.ClimateKeeperAction = mode;
  request.manual_override = override_;
  return this->executeCarServerAction(ctx, action);
}

}  // namespace tesla::vehicle
