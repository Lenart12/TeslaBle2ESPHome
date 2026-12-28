#pragma once
// Helpers around lib/car_worker/stream.proto (nanopb-generated stream.pb.{h,c}) for CarServer streaming messages.

#include <array>
#include <cstdint>
#include <string>

#include "go/go.h"
#include "go/proto.h"
#include "pkg/vehicle/vehicle.h"
#include "stream.pb.h"

namespace esphome::tesla_ble::stream_proto {

using ::tesla::ByteView;
using ::tesla::bytes;
using ::tesla::vehicle::StateCategory;
namespace proto = ::tesla::proto;

constexpr uint32_t category_bit(StateCategory category) { return 1u << size_t(category); }

/// Order in which groups are added during staged cold-start subscription so each initial push stays under BLE MTU.
constexpr std::array<StateCategory, 7> kStreamOrder = {
    StateCategory::Charge,
    StateCategory::Climate,
    StateCategory::Closures,
    StateCategory::Drive,
    StateCategory::Location,
    StateCategory::ChargeSchedule,
    StateCategory::PreconditioningSchedule,
};

// The car sends a group that changed at most this often. Slower for groups with values that drift all the time, because
// the car sometimes misses a write while it sends a lot, and that costs the link.
constexpr int32_t FAST_UPDATE_MS = 500;
constexpr int32_t CHARGE_UPDATE_MS = 1000;
constexpr int32_t SLOW_UPDATE_MS = 2000;

/// Encodes CarServer.Action { vehicleAction { vehicleDataSubscription (37) { ... } } }.
inline bytes encode_vehicle_data_subscription(int32_t duration_s, int32_t ping_s, uint32_t group_mask) {
  proto::Message<Stream_Action> action;
  action.has_vehicleAction = true;
  action.vehicleAction.which_vehicle_action_msg = Stream_VehicleAction_vehicleDataSubscription_tag;
  auto &sub = action.vehicleAction.vehicle_action_msg.vehicleDataSubscription;
  sub.subscription_duration_s = duration_s;
  sub.subscription_ping_s = ping_s > 0 ? ping_s : 30;  // 0 triggers a ~50 ms ping flood from the car
  if (group_mask & category_bit(StateCategory::Charge))
    sub.charge_state_max_update_rate_ms = CHARGE_UPDATE_MS;
  if (group_mask & category_bit(StateCategory::Climate))
    sub.climate_state_max_update_rate_ms = SLOW_UPDATE_MS;
  if (group_mask & category_bit(StateCategory::Drive))
    sub.drive_state_max_update_rate_ms = FAST_UPDATE_MS;
  if (group_mask & category_bit(StateCategory::Location))
    sub.location_state_max_update_rate_ms = SLOW_UPDATE_MS;
  if (group_mask & category_bit(StateCategory::Closures))
    sub.closures_state_max_update_rate_ms = FAST_UPDATE_MS;
  if (group_mask & category_bit(StateCategory::ChargeSchedule))
    sub.charge_schedule_state_max_update_rate_ms = SLOW_UPDATE_MS;
  if (group_mask & category_bit(StateCategory::PreconditioningSchedule))
    sub.preconditioning_schedule_state_max_update_rate_ms = SLOW_UPDATE_MS;
  return proto::Marshal(action).first;
}

/// Adds the timestamps of a push to an ack, which can cover several pushes. Returns whether there were any.
inline bool add_to_ack(const CarServer_VehicleData &data, Stream_VehicleDataAck &ack) {
  bool any = false;
  const auto set = [&](bool present, const google_protobuf_Timestamp &ts, bool &has_dst,
                       google_protobuf_Timestamp &dst) {
    if (!present)
      return;
    has_dst = true;
    dst = ts;
    any = true;
  };
  set(data.has_charge_state && data.charge_state.has_timestamp, data.charge_state.timestamp, ack.has_charge_state,
      ack.charge_state);
  set(data.has_climate_state && data.climate_state.has_timestamp, data.climate_state.timestamp, ack.has_climate_state,
      ack.climate_state);
  set(data.has_closures_state && data.closures_state.has_timestamp, data.closures_state.timestamp,
      ack.has_closures_state, ack.closures_state);
  set(data.has_drive_state && data.drive_state.has_timestamp, data.drive_state.timestamp, ack.has_drive_state,
      ack.drive_state);
  set(data.has_location_state && data.location_state.has_timestamp, data.location_state.timestamp,
      ack.has_location_state, ack.location_state);
  set(data.has_charge_schedule_state && data.charge_schedule_state.has_timestamp,
      data.charge_schedule_state.timestamp, ack.has_charge_schedule_state, ack.charge_schedule_state);
  set(data.has_preconditioning_schedule_state && data.preconditioning_schedule_state.has_timestamp,
      data.preconditioning_schedule_state.timestamp, ack.has_preconditioning_schedule_state,
      ack.preconditioning_schedule_state);
  return any;
}

/// Encodes CarServer.Action { vehicleAction { vehicleDataAck (38) { ... } } }.
inline bytes encode_vehicle_data_ack(const Stream_VehicleDataAck &ack) {
  proto::Message<Stream_Action> action;
  action.has_vehicleAction = true;
  action.vehicleAction.which_vehicle_action_msg = Stream_VehicleAction_vehicleDataAck_tag;
  action.vehicleAction.vehicle_action_msg.vehicleDataAck = ack;
  return proto::Marshal(action).first;
}

/// Encodes CarServer.Action { vehicleAction { cancelVehicleDataSubscription (171) {} } }.
inline bytes encode_cancel_vehicle_data_subscription() {
  proto::Message<Stream_Action> action;
  action.has_vehicleAction = true;
  action.vehicleAction.which_vehicle_action_msg = Stream_VehicleAction_cancelVehicleDataSubscription_tag;
  return proto::Marshal(action).first;
}

/// Returns the error string from CarServer.Response field 6 (VehicleDataSubscriptionResponse), if any.
inline std::string subscription_response_error(ByteView raw) {
  proto::Message<Stream_Response> resp;
  if (proto::Unmarshal(raw, &resp) != nullptr || !resp.has_vehicle_data_subscription_response ||
      resp.vehicle_data_subscription_response.error == nullptr)
    return {};
  return resp.vehicle_data_subscription_response.error;
}

}  // namespace esphome::tesla_ble::stream_proto
