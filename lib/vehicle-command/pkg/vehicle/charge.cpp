// Port of pkg/vehicle/charge.go: commands related to vehicle charging.

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

namespace {
/// Copies a schedule. The copy gets its own name, because the action frees it.
template<typename T> void copySchedule(T *to, const T &from) {
  *to = from;
  to->name = nullptr;
  if (from.name != nullptr)
    proto::SetString(to->name, from.name);
}
}  // namespace

error Vehicle::AddChargeSchedule(const Context &ctx, const ChargeSchedule &schedule) {
  TESLA_VEHICLE_ACTION(addChargeScheduleAction);
  copySchedule(&request, schedule);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::RemoveChargeSchedule(const Context &ctx, uint64_t id) {
  TESLA_VEHICLE_ACTION(removeChargeScheduleAction);
  request.id = id;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::BatchRemoveChargeSchedules(const Context &ctx, bool home, bool work, bool other) {
  TESLA_VEHICLE_ACTION(batchRemoveChargeSchedulesAction);
  request.home = home;
  request.work = work;
  request.other = other;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::AddPreconditionSchedule(const Context &ctx, const PreconditionSchedule &schedule) {
  TESLA_VEHICLE_ACTION(addPreconditionScheduleAction);
  copySchedule(&request, schedule);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::RemovePreconditionSchedule(const Context &ctx, uint64_t id) {
  TESLA_VEHICLE_ACTION(removePreconditionScheduleAction);
  request.id = id;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::BatchRemovePreconditionSchedules(const Context &ctx, bool home, bool work, bool other) {
  TESLA_VEHICLE_ACTION(batchRemovePreconditionSchedulesAction);
  request.home = home;
  request.work = work;
  request.other = other;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChangeChargeLimit(const Context &ctx, int32_t chargeLimitPercent) {
  TESLA_VEHICLE_ACTION(chargingSetLimitAction);
  request.percent = chargeLimitPercent;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChargeStart(const Context &ctx) {
  TESLA_VEHICLE_ACTION(chargingStartStopAction);
  request.which_charging_action = CarServer_ChargingStartStopAction_start_tag;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChargeStop(const Context &ctx) {
  TESLA_VEHICLE_ACTION(chargingStartStopAction);
  request.which_charging_action = CarServer_ChargingStartStopAction_stop_tag;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChargeMaxRange(const Context &ctx) {
  TESLA_VEHICLE_ACTION(chargingStartStopAction);
  request.which_charging_action = CarServer_ChargingStartStopAction_start_max_range_tag;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetChargingAmps(const Context &ctx, int32_t amps) {
  TESLA_VEHICLE_ACTION(setChargingAmpsAction);
  request.charging_amps = amps;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ChargeStandardRange(const Context &ctx) {
  TESLA_VEHICLE_ACTION(chargingStartStopAction);
  request.which_charging_action = CarServer_ChargingStartStopAction_start_standard_tag;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::OpenChargePort(const Context &ctx) { return this->ChargePortOpen(ctx); }

error Vehicle::CloseChargePort(const Context &ctx) { return this->ChargePortClose(ctx); }

error Vehicle::ScheduleDeparture(const Context &ctx, go::Duration departAt, go::Duration offPeakEndTime,
                                 ChargingPolicy preconditioning, ChargingPolicy offpeak) {
  if (departAt < go::Duration::zero() || departAt > go::hours(24))
    return errors::New("invalid departure time");
  TESLA_VEHICLE_ACTION(scheduledDepartureAction);
  request.enabled = true;
  request.departure_time = departAt / go::minutes(1);
  request.has_preconditioning_times = preconditioning != ChargingPolicy::Off;
  request.preconditioning_times.which_times = preconditioning == ChargingPolicy::AllDays
                                                  ? CarServer_PreconditioningTimes_all_week_tag
                                                  : CarServer_PreconditioningTimes_weekdays_tag;
  request.has_off_peak_charging_times = offpeak != ChargingPolicy::Off;
  request.off_peak_charging_times.which_times = offpeak == ChargingPolicy::AllDays
                                                    ? CarServer_OffPeakChargingTimes_all_week_tag
                                                    : CarServer_OffPeakChargingTimes_weekdays_tag;
  request.off_peak_hours_end_time = offPeakEndTime / go::minutes(1);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ScheduleCharging(const Context &ctx, bool enabled, go::Duration timeAfterMidnight) {
  TESLA_VEHICLE_ACTION(scheduledChargingAction);
  request.enabled = enabled;
  request.charging_time = timeAfterMidnight / go::minutes(1);
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::ClearScheduledDeparture(const Context &ctx) {
  TESLA_VEHICLE_ACTION(scheduledDepartureAction);
  request.enabled = false;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetLowPowerMode(const Context &ctx, bool enable) {
  TESLA_VEHICLE_ACTION(setLowPowerModeAction);
  request.low_power_mode = enable;
  return this->executeCarServerAction(ctx, action);
}

error Vehicle::SetKeepAccessoryPowerMode(const Context &ctx, bool enable) {
  TESLA_VEHICLE_ACTION(setKeepAccessoryPowerModeAction);
  request.keep_accessory_power_mode = enable;
  return this->executeCarServerAction(ctx, action);
}

}  // namespace tesla::vehicle
