#include "car_worker.h"

#include <algorithm>
#include <chrono>
#ifdef USE_TESLA_BLE_DEBUG
#include <cstdio>
#endif
#include <limits>

#include "go/log.h"
#include "passive_auth_proto.h"
#include "stream_proto.h"

namespace esphome::tesla_ble {

using namespace ::tesla;
using go::After;
using go::Select;
using protocol::DomainInfotainment;
using protocol::DomainVCSEC;

static const error ERR_NOT_IN_RANGE = errors::New("the car is not in range");
static const error ERR_LINK_LOST = errors::New("the connection to the car was lost");
static const error ERR_TOO_LATE = errors::New("the car did not answer in time");
static const error ERR_ASLEEP = errors::New("the car did not wake up");
static const error ERR_WRONG_CAR = errors::New("this is not the car that was paired. Pair again if its computer was replaced");
static const error ERR_KEY_EXPORT = errors::New("could not read the new key");
static constexpr int MAX_FAILURES = 3;
static constexpr uint32_t LEGACY_COUNTER_STRIDE = 64;
static constexpr auto PASSIVE_TOKEN_MAX_AGE = go::seconds(5);

static std::string describe(const char *what, const error &err) {
  return std::string(what) + ": " + (errors::Is(err, go::DeadlineExceeded) ? ERR_TOO_LATE : err)->String();
}

#ifdef USE_TESLA_BLE_DEBUG
static std::string hex_mask(uint32_t mask) {
  char buf[16];
  snprintf(buf, sizeof(buf), "0x%02x", unsigned(mask));
  return buf;
}
#endif

/// The car answered, but with a no. Anything that is worth a retry was already retried.
static bool is_refusal(const error &err) {
  return errors::As<protocol::NominalError>(err) != nullptr || errors::As<protocol::RoutableMessageError>(err) != nullptr;
}

static bool body_status_differs(const BodyStatus &a, const BodyStatus &b) {
  if (a.vehicleLockState != b.vehicleLockState || a.vehicleSleepStatus != b.vehicleSleepStatus ||
      a.userPresence != b.userPresence || a.has_closureStatuses != b.has_closureStatuses)
    return true;
  if (!a.has_closureStatuses)
    return false;
  const auto &ca = a.closureStatuses;
  const auto &cb = b.closureStatuses;
  return ca.frontDriverDoor != cb.frontDriverDoor || ca.frontPassengerDoor != cb.frontPassengerDoor ||
         ca.rearDriverDoor != cb.rearDriverDoor || ca.rearPassengerDoor != cb.rearPassengerDoor ||
         ca.rearTrunk != cb.rearTrunk || ca.frontTrunk != cb.frontTrunk || ca.chargePort != cb.chargePort ||
         ca.tonneau != cb.tonneau;
}

static bool is_body_active(const BodyStatus &status) {
  if (status.userPresence == VCSEC_UserPresence_E_VEHICLE_USER_PRESENCE_PRESENT)
    return true;
  if (!status.has_closureStatuses)
    return false;
  const auto &c = status.closureStatuses;
  const auto open = [](VCSEC_ClosureState_E s) { return s == VCSEC_ClosureState_E_CLOSURESTATE_OPEN; };
  // Exclude chargePort: a plugged-in car that finished charging leaves the charge port open while sleeping.
  return open(c.frontDriverDoor) || open(c.frontPassengerDoor) || open(c.rearDriverDoor) ||
         open(c.rearPassengerDoor) || open(c.rearTrunk) || open(c.frontTrunk) || open(c.tonneau);
}

static bool is_climate_active(const CarServer_ClimateState &c) {
  return (c.which_optional_is_climate_on == CarServer_ClimateState_is_climate_on_tag &&
          c.optional_is_climate_on.is_climate_on) ||
         (c.which_optional_is_preconditioning == CarServer_ClimateState_is_preconditioning_tag &&
          c.optional_is_preconditioning.is_preconditioning) ||
         (c.which_optional_is_front_defroster_on == CarServer_ClimateState_is_front_defroster_on_tag &&
          c.optional_is_front_defroster_on.is_front_defroster_on) ||
         (c.which_optional_is_rear_defroster_on == CarServer_ClimateState_is_rear_defroster_on_tag &&
          c.optional_is_rear_defroster_on.is_rear_defroster_on) ||
         (c.which_optional_cabin_overheat_protection_actively_cooling ==
              CarServer_ClimateState_cabin_overheat_protection_actively_cooling_tag &&
          c.optional_cabin_overheat_protection_actively_cooling.cabin_overheat_protection_actively_cooling);
}

static bool is_in_drive(const CarServer_DriveState &d) {
  if (!d.has_shift_state)
    return false;
  const auto t = d.shift_state.which_type;
  return t == CarServer_ShiftState_D_tag || t == CarServer_ShiftState_R_tag || t == CarServer_ShiftState_N_tag;
}

void CarWorker::link_up(int mtu) {
#ifdef USE_TESLA_BLE_DEBUG
  this->debug_last_mtu_.store(mtu, std::memory_order_relaxed);
#endif
  this->conn_.Reset(mtu);
  this->link_ = Context::WithCancel(this->stop_);
  this->beacons_.Clear();
  this->links_.Clear();
  this->links_.TrySend(Context(this->link_));
}

void CarWorker::link_down() { this->link_.Cancel(); }

bool CarWorker::send(Operation &&operation) {
  operation.deadline = go::Now() + this->command_timeout;
  if (!this->operations_.TrySend(std::move(operation)))
    return false;
  this->cancel_poll_();
  return true;
}

bool CarWorker::pair() {
  return this->send({"Pair", Target::LINK, [this](Vehicle &vehicle, const Context &ctx) {
                       error err = vehicle.SendAddKeyRequestWithRole(ctx, this->key_->PublicBytes(), this->role,
                                                                     VCSEC_KeyFormFactor_KEY_FORM_FACTOR_CLOUD_KEY);
                       if (err == nullptr) {
                         this->car_key.clear();
                         this->invalidate_verification_(vehicle);
                       }
                       return err;
                     }});
}

void CarWorker::set_passive_entry(bool enabled) {
  const bool was = this->passive_entry_.exchange(enabled);
  if (enabled && !was) {
    this->passive_prompt_pending_.store(true);
    this->passive_revoke_pending_.store(false);
  } else if (!enabled && was) {
    this->passive_prompt_pending_.store(false);
    this->passive_revoke_pending_.store(true);
  }
  this->broadcast_wake_.TrySend({});
}

void CarWorker::stop() { this->stop_.Cancel(); }

void CarWorker::set_poll_context_(const Context &ctx) {
  std::lock_guard<std::mutex> lock(this->poll_mutex_);
  this->poll_context_ = ctx;
}

void CarWorker::cancel_poll_() {
  std::lock_guard<std::mutex> lock(this->poll_mutex_);
  this->poll_context_.Cancel();
}

void CarWorker::run() {
  this->legacy_counter_ = this->legacy_counter;
  this->legacy_counter_persisted_ = this->legacy_counter;
  while (const auto link = this->wait_for_link_())
    this->serve_(*link);
}

/// Waits for the BLE link. Short interruptions don't count as offline, and commands wait for them to end.
std::optional<Context> CarWorker::wait_for_link_() {
  if (!this->lost_at_.has_value()) {
    this->lost_at_ = go::Now();
    this->offline_at_ = *this->lost_at_ + this->offline_delay;
  }
  while (this->stop_.Err() == nullptr) {
    const auto left = this->offline_at_ - go::Now();
    if (left > go::Duration::zero()) {
      Select(nullptr, this->stop_.Done(), this->links_, this->beacons_, After(left));
    } else {
      this->set_connected_(false);
      if (!this->pending_.has_value()) {
        if (Select(nullptr, this->stop_.Done(), this->links_, this->beacons_, this->operations_) == 3)
          this->pending_ = this->operations_.TryRecv();
      }
      if (this->pending_.has_value())
        this->events_->on_command_error(describe(this->pending_->name, ERR_NOT_IN_RANGE));
      this->pending_.reset();
    }
    if (auto link = this->links_.TryRecv(); link.has_value() && link->Err() == nullptr)
      return link;
    if (this->beacons_.TryRecv().has_value()) {
      if (this->connected_)
        this->offline_at_ = *this->lost_at_ + this->connect_timeout;  // not from now, or a flapping link never ends
      else if (this->offline_at_ <= go::Now())
        this->offline_at_ = go::Now() + this->connect_timeout;
    }
  }
  return std::nullopt;
}

/// Loads or creates the private key. This waits for the first link, because the radio feeds the random generator.
error CarWorker::prepare_key_() {
  if (this->key_ != nullptr)
    return nullptr;
  if (!this->stored_key.empty()) {
    this->key_ = authentication::UnmarshalECDHPrivateKey(this->stored_key);
    return this->key_ != nullptr ? nullptr : authentication::ErrInvalidPrivateKey;
  }
  auto [key, err] = authentication::NewECDHPrivateKey();
  if (err != nullptr)
    return err;
  const bytes scalar = key->PrivateBytes();
  if (scalar.empty())
    return ERR_KEY_EXPORT;
  this->key_ = std::move(key);
  this->events_->on_new_key(scalar);
  return nullptr;
}

/// Polls and runs commands until the link is gone. Every link gets new sessions.
void CarWorker::serve_(const Context &link) {
  std::unique_ptr<Vehicle> vehicle;
  struct StreamCleanup {
    CarWorker *worker;
    ~StreamCleanup() {
      worker->clear_stream_();
#ifdef USE_TESLA_BLE_DEBUG
      worker->verified_ = false;
      worker->events_->on_debug_ble_link(false, 0);
      worker->emit_debug_stream_state_();
#endif
    }
  } stream_cleanup{this};
#ifdef USE_TESLA_BLE_DEBUG
  this->events_->on_debug_ble_link(true, this->debug_last_mtu_.load(std::memory_order_relaxed));
  this->events_->on_debug_worker_heartbeat();
  this->emit_debug_stream_state_();
#endif
  error err = this->prepare_key_();
  if (err == nullptr)
    std::tie(vehicle, err) = vehicle::NewVehicle(&this->conn_, this->key_);
  if (err == nullptr) {
    vehicle->dispatcher->SetBroadcastHandler(
        [this](const universal::RoutableMessage &message) { this->on_broadcast_(message); });
    vehicle->dispatcher->SetUnwrappedHandler([this](ByteView raw) { return this->handle_passive_vcsec_(raw); });
    err = vehicle->Connect(link);
  }
  if (err != nullptr) {
    this->events_->on_poll_error(describe("Connect", err));
    this->client_->CancelConnection();
    Select(nullptr, link.Done());
    return;
  }

  WorkerTimer worker_timer(this, link, *vehicle);
  vehicle->dispatcher->SetTimer(&worker_timer);

  int failures = 0;
  go::Time retry_at{};
  this->body.last.reset();
  this->broadcast_poll_at_.reset();
  this->broadcast_wake_.Clear();
  this->stream_retry_at_ = {};
  this->verified_ = false;
  this->legacy_session_.reset();
  this->legacy_counter_synced_ = false;
  this->passive_used_on_link_ = false;
  this->passive_revoke_pending_.store(false);
  this->last_auth_token_.clear();
  this->last_answered_token_.clear();
  this->last_auth_level_ = PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE;
  this->legacy_passive_retry_at_ = {};
  this->last_passive_action_ = PassiveAction::NONE;
  this->passive_iv_retry_count_ = 0;
  this->auth_request_pending_ = false;
  while (true) {
    // The library keeps a session even if the car doesn't know the key, and the next poll would mistake it for a good one
    if (errors::Is(err, protocol::ErrKeyNotPaired) || errors::Is(err, ERR_WRONG_CAR))
      this->invalidate_verification_(*vehicle);

    // Created before looking at the queue, so that a command always cancels the poll or is seen first
    const auto poll = Context::WithCancel(link);
    this->set_poll_context_(poll);
    this->drain_stream_(link, *vehicle);
    if (!this->pending_.has_value())
      this->pending_ = this->operations_.TryRecv();
    if (!this->pending_.has_value() && go::Now() >= this->next_passive_wake_())
      this->maintain_passive_entry_(link, *vehicle);
    if (!this->pending_.has_value())
      this->maintain_stream_(link, poll, *vehicle);
    if (link.Err() != nullptr)
      return;

    const auto poll_at = std::max(retry_at, this->next_poll_());
    const auto wake_at = this->next_stream_wake_(poll_at);
    const auto stream = this->stream_recv_;  // the timer may end the stream during the wait
    auto &stream_ch = stream != nullptr ? stream->Recv() : this->no_stream_;
    if (!this->pending_.has_value()) {
      const int woke = Select(vehicle->dispatcher.get(), link.Done(), this->operations_, this->broadcast_wake_,
                              stream_ch, After(wake_at - go::Now()));
      if (woke == 0)
        return;
      this->broadcast_wake_.Clear();
      this->drain_stream_(link, *vehicle);
      this->pending_ = this->operations_.TryRecv();
      if (!this->pending_.has_value() && (woke == 2 || woke == 3 || (woke == 4 && go::Now() < poll_at)))
        continue;
    }

    if (this->pending_.has_value()) {
      bool sent = false;
      err = this->execute_(link, *vehicle, *this->pending_, &sent);
      if (err != nullptr) {
        if (errors::Is(err, protocol::ErrKeyNotPaired) || errors::Is(err, ERR_WRONG_CAR))
          this->invalidate_verification_(*vehicle);
        const bool lost = link.Err() != nullptr;
        if (lost && !(sent && protocol::MayHaveSucceeded(err)))
          return;  // the car can't have run it yet, so the next link can
        this->events_->on_command_error(describe(this->pending_->name, lost ? ERR_LINK_LOST : err));
      }
      if (this->pending_->group.has_value()) {
        this->drain_stream_(link, *vehicle);  // a push from before the command doesn't replace the read after it
        this->changed_ = this->pending_->group;
        this->groups[size_t(*this->changed_)].last.reset();
      }
      this->pending_.reset();
      this->start_fast_polling_();
      retry_at = {};
      continue;
    }

    bool reachable = false;
    err = this->poll_(poll, *vehicle, &reachable);
    if (poll.Err() != nullptr)
      continue;  // interrupted by a command or by the end of the link
    if (err == nullptr) {
      failures = 0;
      retry_at = {};
      this->events_->on_poll_success();
      continue;
    }
    this->events_->on_poll_error(describe("Poll", err));
    if (errors::Is(err, protocol::ErrKeyNotPaired) || errors::Is(err, ERR_WRONG_CAR)) {
      this->invalidate_verification_(*vehicle);
      this->set_connected_(false);  // but keep the link, because Pair needs it
      retry_at = go::Now() + std::min(this->unpaired_interval, this->body.wait(false, this->is_fast_polling_()));
    } else if (++failures < MAX_FAILURES) {
      retry_at = go::Now() + this->retry_delay;
    } else if (reachable) {
      retry_at = go::Now() + this->body.interval;  // only infotainment fails: don't keep hammering it
    } else {
      this->set_connected_(false);
      this->client_->CancelConnection();  // start over with a new link
      Select(nullptr, link.Done());
      return;
    }
  }
}

/// Anyone can advertise the car's name and start a session with keys of their own, so the car's key has to be the one from
/// after pairing.
error CarWorker::start_body_session_(const Context &ctx, Vehicle &vehicle) {
  if (error err = vehicle.StartSession(ctx, {DomainVCSEC}))
    return err;
  const ByteView key = vehicle.dispatcher->RemotePublicKey(DomainVCSEC);
  if (this->car_key.empty()) {
    this->car_key.assign(key.begin(), key.end());
    this->events_->on_car_key(this->car_key);
  }
  return Equal(this->car_key, key) ? nullptr : ERR_WRONG_CAR;
}

/// Asks again if the car doesn't answer. Only for what is harmless to repeat.
error CarWorker::repeat_(const Context &ctx, Vehicle &vehicle, go::Duration timeout, go::Duration pause,
                         const std::function<error(const Context &)> &ask) {
  while (true) {
    const auto attempt = Context::WithTimeout(ctx, timeout);
    const error err = ask(attempt);
    if (err == nullptr || is_refusal(err) || (attempt.Err() == nullptr && !protocol::MayHaveSucceeded(err)))
      return err;
    if (Select(vehicle.dispatcher.get(), ctx.Done(), After(pause)) == 0)
      return err;
  }
}

/// Everything that has to happen before a command can be sent.
error CarWorker::prepare_(const Context &ctx, Vehicle &vehicle, Target target) {
  if (target == Target::LINK)
    return nullptr;
  if (error err = this->start_body_session_(ctx, vehicle))
    return err;
  if (target == Target::BODY)
    return nullptr;
  if (error err = this->wake_(ctx, vehicle))
    return err;
  return vehicle.StartSession(ctx, {DomainInfotainment});
}

error CarWorker::execute_(const Context &link, Vehicle &vehicle, const Operation &operation, bool *sent) {
  const auto ctx = Context::WithTimeout(link, operation.deadline - go::Now());
  if (ctx.Err() != nullptr)
    return ERR_TOO_LATE;
  if (error err = this->repeat_(ctx, vehicle, this->answer_timeout, this->retry_delay, [&](const Context &attempt) {
        return this->prepare_(attempt, vehicle, operation.target);
      }))
    return err;
  if (operation.target == Target::INFOTAINMENT) {
    if (error err = this->wait_for_infotainment_(ctx, vehicle))
      return err;
  }
  *sent = true;
  return operation.run(vehicle, Context::WithTimeout(link, this->result_timeout));
}

error CarWorker::wait_for_infotainment_(const Context &ctx, Vehicle &vehicle) {
  if (this->infotainment_ready_)
    return nullptr;
  const error err = this->repeat_(ctx, vehicle, this->ready_timeout, {},
                                  [&](const Context &attempt) { return vehicle.Ping(attempt); });
  if (err != nullptr && !is_refusal(err))
    return err;
  this->infotainment_ready_ = true;
  return nullptr;
}

error CarWorker::wake_(const Context &ctx, Vehicle &vehicle) {
  for (bool asked = false;; asked = true) {
    const auto [status, err] = vehicle.BodyControllerState(ctx);
    if (err != nullptr)
      return err;
    if (status.has_value() && status->vehicleSleepStatus == VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE)
      return nullptr;
    this->infotainment_ready_ = false;
    if (!asked) {
      if (error wakeErr = vehicle.Wakeup(ctx))
        return wakeErr;
    }
    if (Select(vehicle.dispatcher.get(), ctx.Done(), After(this->retry_delay)) == 0)
      return ERR_ASLEEP;
  }
}

void CarWorker::start_fast_polling_() { this->fast_until_ = go::Now() + this->fast_time; }

go::Time CarWorker::next_poll_() const {
  const bool fast = this->is_fast_polling_();
  auto next = this->body.due(this->charging_, fast);
  if (this->broadcast_poll_at_.has_value())
    next = std::min(next, *this->broadcast_poll_at_);
  if (this->awake_) {
    for (size_t i = 0; i < this->groups.size(); i++) {
      if (this->groups[i].enabled)
        next = std::min(next, this->group_due_(StateCategory(i)));
    }
  }
  return next;
}

/// Reads the body controller, and then every group that is due.
error CarWorker::poll_(const Context &poll, Vehicle &vehicle, bool *reachable) {
  const auto start = go::Now();
  const auto ctx = Context::WithTimeout(poll, this->poll_timeout);
  if (this->broadcast_poll_at_.has_value()) {  // a broadcast during this read asks for another one
    this->broadcast_poll_at_.reset();
    this->last_broadcast_poll_ = start;
    this->body.last.reset();  // until it succeeds
  }
  if (error err = this->start_body_session_(ctx, vehicle))
    return err;
  std::optional<BodyStatus> status;
  if (error err = this->repeat_(ctx, vehicle, this->answer_timeout, this->retry_delay, [&](const Context &attempt) {
        auto [value, valueErr] = vehicle.BodyControllerState(attempt);
        status = std::move(value);
        return valueErr;
      }))
    return err;
  if (!status.has_value())
    return protocol::ErrBadResponse;
  *reachable = true;
#ifdef USE_TESLA_BLE_DEBUG
  const bool was_verified = this->verified_;
  const bool was_awake = this->awake_;
#endif
  this->verified_ = true;
  this->lost_at_.reset();
  this->body.last = start;
  // Also after waking up, but not on the first status, or when only the link was lost
  const bool changed = this->last_body_status_.has_value() && body_status_differs(*status, *this->last_body_status_);
  this->last_body_status_ = *status;
  this->events_->on_body_status(&*status);
  this->set_connected_(true);

  const bool awake = status->vehicleSleepStatus == VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
#ifdef USE_TESLA_BLE_DEBUG
  if (!was_verified)
    this->events_->on_debug_event(std::string("verified awake=") + (awake ? "1" : "0"));
  else if (awake != was_awake)
    this->events_->on_debug_event(awake ? "car_awake" : "car_asleep");
#endif
  if (awake && !this->awake_) {
    this->start_fast_polling_();
    for (auto &group : this->groups)
      group.last.reset();
  }
  if (!awake && this->awake_ && this->unknown_while_asleep)
    this->forget_groups_();
  this->awake_ = awake;
  this->body_active_ = awake && is_body_active(*status);
  if (!awake) {  // the groups can't be read without waking it
    this->charging_ = this->climate_active_ = this->in_drive_ = false;
    this->stream_change_until_ = {};
    this->infotainment_ready_ = false;
    this->clear_stream_();
#ifdef USE_TESLA_BLE_DEBUG
    this->emit_debug_stream_state_();
    this->events_->on_debug_worker_heartbeat();
#endif
    return nullptr;
  }
  if (changed)
    this->stream_change_until_ = go::Now() + this->stream_change_duration;

  const size_t first = this->changed_.has_value() ? size_t(*this->changed_) : 0;
  for (size_t n = 0; n < this->groups.size(); n++) {
    const size_t i = n == 0 ? first : n <= first ? n - 1 : n;
    auto &group = this->groups[i];
    const auto category = StateCategory(i);
    if (!group.enabled || this->group_due_(category) > start)
      continue;
    if (error sessionErr = vehicle.StartSession(ctx, {DomainInfotainment}))
      return sessionErr;
    if (error readyErr = this->wait_for_infotainment_(ctx, vehicle))
      return readyErr;
    std::shared_ptr<const VehicleData> data;
    const auto limit = Context::WithTimeout(ctx, 2 * this->answer_timeout + this->retry_delay);  // asks twice
    const auto read = [&](const Context &attempt) {
      auto [value, valueErr] = vehicle.GetState(attempt, category);
      data = std::move(value);
      return valueErr;
    };
    const error dataErr = this->repeat_(limit, vehicle, this->answer_timeout, this->retry_delay, read);
    if (dataErr != nullptr) {
      if (ctx.Err() != nullptr || (limit.Err() == nullptr && !is_refusal(dataErr)))
        return dataErr;
      LOG_INFO("No data for category %d: %s", int(i), dataErr->String().c_str());  // but the others may still work
#ifdef USE_TESLA_BLE_DEBUG
      this->events_->on_debug_event("poll_skip cat=" + std::to_string(i) + ": " + dataErr->String());
#endif
    }
    this->update_activity_(category, data.get());
    group.last = start;
    if (this->changed_ == category)
      this->changed_.reset();
    this->events_->on_vehicle_data(category, std::move(data));
  }
#ifdef USE_TESLA_BLE_DEBUG
  this->emit_debug_stream_state_();
  this->events_->on_debug_worker_heartbeat();
#endif
  return nullptr;
}

void CarWorker::set_connected_(bool connected) {
  if (this->connected_ == connected)
    return;
  this->connected_ = connected;
  if (connected) {
    this->start_fast_polling_();
  } else {
    this->awake_ = this->charging_ = this->climate_active_ = this->in_drive_ = this->body_active_ = false;
    this->infotainment_ready_ = false;
    this->events_->on_body_status(nullptr);
    this->forget_groups_();
  }
  this->events_->on_car_connected(connected);
}

void CarWorker::forget_groups_() {
  for (size_t i = 0; i < this->groups.size(); i++) {
    if (this->groups[i].enabled)
      this->events_->on_vehicle_data(StateCategory(i), nullptr);
  }
}

/// Unauthenticated VCSEC status broadcasts only trigger an immediate authenticated BodyControllerState poll.
void CarWorker::on_broadcast_(const universal::RoutableMessage &message) {
  const ByteView payload = universal::GetProtobufMessageAsBytes(message);
  if (this->handle_passive_vcsec_(payload))
    return;
  auto from_vcsec = std::make_unique<vcsec::FromVCSECMessage>();
  if (proto::Unmarshal(payload, from_vcsec.get()) != nullptr)
    return;
  if (from_vcsec->which_sub_message != VCSEC_FromVCSECMessage_vehicleStatus_tag)
    return;
  const BodyStatus &status = from_vcsec->sub_message.vehicleStatus;
  if (this->last_body_status_.has_value() && !body_status_differs(status, *this->last_body_status_))
    return;
  if (this->broadcast_poll_at_.has_value())
    return;
  // One that comes too soon waits for the cooldown, because it may be the last one for a while
  this->broadcast_poll_at_ = go::Now();
  if (this->last_broadcast_poll_.has_value())
    this->broadcast_poll_at_ =
        std::max(*this->broadcast_poll_at_, *this->last_broadcast_poll_ + this->broadcast_cooldown);
  this->broadcast_wake_.TrySend({});
#ifdef USE_TESLA_BLE_DEBUG
  this->events_->on_debug_event("vcsec_broadcast");
#endif
}

void CarWorker::invalidate_verification_(Vehicle &vehicle) {
  this->verified_ = false;
  this->legacy_session_.reset();
  this->legacy_counter_synced_ = false;
  vehicle.dispatcher->ClearSessions();
}

bool CarWorker::handle_passive_vcsec_(ByteView raw) {
  if (raw.empty())
    return false;
  auto msg = std::make_unique<proto::Message<PassiveAuth_FromVCSECMessage>>();
  if (proto::Unmarshal(raw, msg.get()) != nullptr)
    return false;
  switch (msg->which_sub_message) {
    case PassiveAuth_FromVCSECMessage_authenticationRequest_tag: {
      const auto &req = msg->sub_message.authenticationRequest;
      const ByteView tok = req.has_sessionInfo ? proto::GetBytes(req.sessionInfo.token) : ByteView{};
      if (tok.size() != passive_auth::kTokenLength)
        return false;
      if (req.requestedLevel != PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_UNLOCK &&
          req.requestedLevel != PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_DRIVE)
        return true;
      if (!Equal(tok, this->last_auth_token_)) {
        this->last_auth_token_.assign(tok.begin(), tok.end());
        this->passive_iv_retry_count_ = 0;
#ifdef USE_TESLA_BLE_DEBUG
        if (this->passive_entry_.load() || this->passive_used_on_link_)
          this->events_->on_debug_event("passive_req lvl=" + std::to_string(unsigned(req.requestedLevel)));
#endif
      }
      this->last_auth_level_ = req.requestedLevel;
      this->last_auth_rx_at_ = go::Now();
      if (!Equal(this->last_auth_token_, this->last_answered_token_)) {
        this->auth_request_pending_ = true;
        if (this->passive_entry_.load() || this->passive_used_on_link_)
          this->broadcast_wake_.TrySend({});
      }
      return true;
    }
    case PassiveAuth_FromVCSECMessage_commandStatus_tag: {
      const auto &cs = msg->sub_message.commandStatus;
      if (!cs.has_signedMessageStatus)
        return false;
      if (!this->verified_ || !this->passive_used_on_link_)
        return true;
      const auto &sms = cs.signedMessageStatus;
      if (cs.operationStatus == VCSEC_OperationStatus_E_OPERATIONSTATUS_OK) {
        this->passive_iv_retry_count_ = 0;
#ifdef USE_TESLA_BLE_DEBUG
        this->events_->on_debug_event("passive_ok ctr=" + std::to_string(sms.counter));
#endif
      } else {
        LOG_WARNING("Passive entry rejected (counter=%u, info=%u)", unsigned(sms.counter),
                    unsigned(sms.signedMessageInformation));
#ifdef USE_TESLA_BLE_DEBUG
        this->events_->on_debug_error("passive_rej ctr=" + std::to_string(sms.counter) +
                                      " info=" + std::to_string(sms.signedMessageInformation));
#endif
        if (sms.signedMessageInformation == passive_auth::kFaultIvSmallerThanExpected) {
          this->legacy_counter_synced_ = false;
          this->legacy_passive_retry_at_ = {};
          if (this->passive_iv_retry_count_ == 0) {
            this->passive_iv_retry_count_ = 1;
            if (this->last_passive_action_ == PassiveAction::TOKEN &&
                this->last_auth_token_.size() == passive_auth::kTokenLength &&
                go::Now() - this->last_auth_rx_at_ < PASSIVE_TOKEN_MAX_AGE) {
              this->last_answered_token_.clear();
              this->auth_request_pending_ = true;
            } else if (this->last_passive_action_ == PassiveAction::PROMPT && this->passive_entry_.load()) {
              this->passive_prompt_pending_.store(true);
            } else if (this->last_passive_action_ == PassiveAction::REVOKE && !this->passive_entry_.load()) {
              this->passive_revoke_pending_.store(true);
            }
          }
          this->broadcast_wake_.TrySend({});
        }
      }
      return true;
    }
    default:
      return false;
  }
}

bool CarWorker::has_fresh_token_() const {
  return this->auth_request_pending_ && this->last_auth_token_.size() == passive_auth::kTokenLength &&
         !Equal(this->last_auth_token_, this->last_answered_token_) &&
         go::Now() - this->last_auth_rx_at_ < PASSIVE_TOKEN_MAX_AGE;
}

go::Time CarWorker::next_passive_wake_() const {
  if (!this->verified_ || this->legacy_counter_ == std::numeric_limits<uint32_t>::max())
    return go::Time::max();
  const bool enabled = this->passive_entry_.load();
  const bool need_work = enabled
                             ? (!this->legacy_counter_synced_ || this->has_fresh_token_() ||
                                this->passive_prompt_pending_.load())
                             : (this->passive_used_on_link_ &&
                                (this->has_fresh_token_() || this->passive_revoke_pending_.load()));
  if (!need_work)
    return go::Time::max();
  return this->legacy_passive_retry_at_;
}

error CarWorker::ensure_legacy_session_(Vehicle &vehicle) {
  if (this->legacy_session_ != nullptr && !this->legacy_key_id_.empty())
    return nullptr;
  const ByteView car_pub = vehicle.dispatcher->RemotePublicKey(DomainVCSEC);
  if (car_pub.size() != 65)
    return errors::New("no VCSEC public key available");
  auto [session, err] = this->key_->Exchange(car_pub);
  if (err != nullptr)
    return err;
  auto [kid, kid_err] = passive_auth::compute_key_id(this->key_->PublicBytes());
  if (kid_err != nullptr)
    return kid_err;
  this->legacy_session_ = std::static_pointer_cast<authentication::NativeSession>(session);
  this->legacy_key_id_ = std::move(kid);
  return nullptr;
}

bool CarWorker::sync_legacy_counter_(const Context &link, Vehicle &vehicle) {
  const auto ctx = Context::WithTimeout(link, this->answer_timeout);
  const bytes req = passive_auth::encode_get_session_data_request(this->legacy_key_id_);
  auto [raw, err] = vehicle.Send(ctx, DomainVCSEC, req, connector::AuthMethod::None);
  if (err != nullptr) {
    LOG_INFO("Passive entry session sync failed: %s", err->String().c_str());
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_error("passive_sync: " + err->String());
#endif
    this->legacy_passive_retry_at_ = go::Now() + this->retry_delay;
    return false;
  }
  auto msg = std::make_unique<proto::Message<PassiveAuth_FromVCSECMessage>>();
  if (proto::Unmarshal(raw, msg.get()) != nullptr ||
      msg->which_sub_message != PassiveAuth_FromVCSECMessage_sessionInfo_tag) {
    LOG_WARNING("Passive entry session sync returned unexpected reply");
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_error("passive_sync: unexpected reply");
#endif
    this->legacy_passive_retry_at_ = go::Now() + this->retry_delay;
    return false;
  }
  this->legacy_counter_ = std::max(this->legacy_counter_, msg->sub_message.sessionInfo.counter);
  if (this->legacy_counter_ == std::numeric_limits<uint32_t>::max())
    LOG_ERROR("Passive entry counter exhausted; pair a new key");
  this->legacy_counter_synced_ = true;
  this->legacy_passive_retry_at_ = {};
#ifdef USE_TESLA_BLE_DEBUG
  this->events_->on_debug_passive_counter(this->legacy_counter_);
  this->events_->on_debug_event("passive_sync ctr=" + std::to_string(this->legacy_counter_));
#endif
  return true;
}

error CarWorker::send_passive_response_(const Context &ctx, PassiveAuth_AuthenticationLevel level,
                                        PassiveAuth_AuthenticationRejection rejection,
                                        PassiveAuth_SignatureType sig_type, ByteView token_aad) {
  if (this->legacy_counter_ == std::numeric_limits<uint32_t>::max()) {
    LOG_ERROR("Passive entry counter exhausted; pair a new key");
    return errors::New("legacy counter exhausted");
  }
  const uint32_t counter = ++this->legacy_counter_;
#ifdef USE_TESLA_BLE_DEBUG
  this->events_->on_debug_passive_counter(counter);
#endif
  if (counter > this->legacy_counter_persisted_) {
    const uint32_t max_u32 = std::numeric_limits<uint32_t>::max();
    this->legacy_counter_persisted_ =
        max_u32 - counter < LEGACY_COUNTER_STRIDE ? max_u32 : counter + LEGACY_COUNTER_STRIDE;
    this->events_->on_legacy_counter(this->legacy_counter_persisted_);
  }
  auto [env, err] = passive_auth::encode_signed_auth_response(this->legacy_session_->gcm, this->legacy_key_id_, counter,
                                                              level, rejection, sig_type, token_aad);
  if (err != nullptr) {
    LOG_WARNING("Passive entry encode failed: %s", err->String().c_str());
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_error("passive_encode: " + err->String());
#endif
    return err;
  }
  this->passive_used_on_link_ = true;
  if (error tx_err = this->conn_.Send(ctx, env)) {
    LOG_WARNING("Passive entry send failed: %s", tx_err->String().c_str());
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_error("passive_tx: " + tx_err->String());
#endif
    return tx_err;
  }
#ifdef USE_TESLA_BLE_DEBUG
  const char *kind =
      rejection == PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_PASSIVE_DISABLED ? "deny"
      : sig_type == PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN                      ? "allow"
      : this->passive_entry_.load()                                                             ? "prompt"
                                                                                                : "revoke";
  this->events_->on_debug_event(std::string("passive_tx ") + kind + " ctr=" + std::to_string(counter));
#endif
  return nullptr;
}

void CarWorker::maintain_passive_entry_(const Context &link, Vehicle &vehicle) {
  if (!this->verified_ || this->legacy_counter_ == std::numeric_limits<uint32_t>::max())
    return;
  if (!this->passive_entry_.load() && !this->passive_used_on_link_) {
    this->passive_revoke_pending_.store(false);
    return;
  }
  const bool need_sync = !this->legacy_counter_synced_;
  if (error err = this->ensure_legacy_session_(vehicle)) {
    LOG_WARNING("Passive entry session error: %s", err->String().c_str());
    this->legacy_passive_retry_at_ = go::Now() + this->retry_delay;
    return;
  }
  if (need_sync && !this->sync_legacy_counter_(link, vehicle))
    return;
  if (!this->verified_ || link.Err() != nullptr)
    return;

  // Re-read the switch after any network sync so toggling off mid-sync never sends DRIVE.
  const bool enabled = this->passive_entry_.load();
  const bool fresh = this->has_fresh_token_();
  const auto send_ctx = Context::WithTimeout(link, this->answer_timeout);
  if (!enabled) {
    if (!this->passive_used_on_link_) {
      this->passive_revoke_pending_.store(false);
      return;
    }
    if (fresh) {
      const bytes token = this->last_auth_token_;
      this->last_passive_action_ = PassiveAction::TOKEN;
      if (this->send_passive_response_(send_ctx, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE,
                                       PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_PASSIVE_DISABLED,
                                       PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN, token) == nullptr) {
        this->last_answered_token_ = token;
        if (Equal(this->last_auth_token_, token))
          this->auth_request_pending_ = false;
        this->passive_revoke_pending_.store(false);
        this->legacy_passive_retry_at_ = {};
      } else {
        this->legacy_passive_retry_at_ = go::Now() + this->retry_delay;
      }
    } else if (this->passive_revoke_pending_.load()) {
      // Prompt VCSEC for a fresh challenge token so we can answer it with PASSIVE_DISABLED right away.
      this->last_passive_action_ = PassiveAction::REVOKE;
      if (this->send_passive_response_(send_ctx, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE,
                                       PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_NONE,
                                       PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM, {}) == nullptr) {
        this->passive_revoke_pending_.store(false);
        this->legacy_passive_retry_at_ = {};
      } else {
        this->legacy_passive_retry_at_ = go::Now() + this->retry_delay;
      }
    }
    return;
  }

  if (fresh) {
    const bytes token = this->last_auth_token_;
    const auto level = this->last_auth_level_;
    this->last_passive_action_ = PassiveAction::TOKEN;
    if (this->send_passive_response_(send_ctx, level,
                                     PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_NONE,
                                     PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM_TOKEN, token) == nullptr) {
      this->last_answered_token_ = token;
      if (Equal(this->last_auth_token_, token))
        this->auth_request_pending_ = false;
      this->passive_prompt_pending_.store(false);
      this->legacy_passive_retry_at_ = {};
    } else {
      this->legacy_passive_retry_at_ = go::Now() + this->retry_delay;
    }
  } else if (this->passive_prompt_pending_.load()) {
    // Prompt VCSEC for a fresh challenge token when toggled on while already connected.
    this->last_passive_action_ = PassiveAction::PROMPT;
    if (this->send_passive_response_(send_ctx, PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE,
                                     PassiveAuth_AuthenticationRejection_AUTHENTICATIONREJECTION_NONE,
                                     PassiveAuth_SignatureType_SIGNATURE_TYPE_AES_GCM, {}) == nullptr) {
      this->passive_prompt_pending_.store(false);
      this->legacy_passive_retry_at_ = {};
    } else {
      this->legacy_passive_retry_at_ = go::Now() + this->retry_delay;
    }
  }
}

uint32_t CarWorker::streamable_mask_() const {
  uint32_t mask = 0;
  for (const auto category : stream_proto::kStreamOrder) {
    if (this->groups[size_t(category)].enabled)
      mask |= stream_proto::category_bit(category);
  }
  return mask;
}

bool CarWorker::should_stream_() const {
  return this->streaming && this->verified_ && this->awake_ && this->streamable_mask_() != 0 &&
         (this->charging_ || this->climate_active_ || this->in_drive_ || this->body_active_ ||
          this->is_fast_polling_() || this->is_recently_changed_());
}

/// Only once the car has pushed it, because it may have nothing to push or drop a push that is too large.
bool CarWorker::is_group_streamed_(StateCategory category) const {
  return this->stream_recv_ != nullptr && (this->stream_subscribed_mask_ & this->stream_acked_mask_ &
                                           stream_proto::category_bit(category)) != 0;
}

/// Pushes count as reads, so a streamed group is only read if none came for its whole interval. Pings don't prove that
/// nothing changed: the car keeps sending them while its pushes are too large to arrive.
go::Time CarWorker::group_due_(StateCategory category) const {
  return this->groups[size_t(category)].due(this->charging_,
                                            this->is_fast_polling_() && !this->is_group_streamed_(category));
}

void CarWorker::update_activity_(StateCategory category, const VehicleData *data) {
  if (category == StateCategory::Charge) {
    this->charging_ = data != nullptr && data->has_charge_state && data->charge_state.has_charging_state &&
                      data->charge_state.charging_state.which_type == CarServer_ChargeState_ChargingState_Charging_tag;
  } else if (category == StateCategory::Climate) {
    this->climate_active_ = data != nullptr && data->has_climate_state && is_climate_active(data->climate_state);
  } else if (category == StateCategory::Drive) {
    this->in_drive_ = data != nullptr && data->has_drive_state && is_in_drive(data->drive_state);
  }
}

go::Time CarWorker::next_stream_wake_(go::Time poll_at) const {
  auto wake_at = poll_at;
  if (!this->should_stream_()) {
    if (this->stream_recv_ != nullptr)
      return go::Now();
    return wake_at;
  }
  const uint32_t target = this->streamable_mask_();
  if (this->stream_recv_ == nullptr)
    return std::min(wake_at, this->stream_retry_at_);
  if (this->is_fast_polling_())
    wake_at = std::min(wake_at, this->fast_until_);
  if (this->is_recently_changed_())
    wake_at = std::min(wake_at, this->stream_change_until_);
  if (this->stream_subscribed_mask_ != target) {
    if (this->stream_stage_pending_ == 0 || (this->stream_acked_mask_ & this->stream_stage_pending_) != 0)
      return go::Now();
    wake_at = std::min(wake_at, this->stream_stage_deadline_);
  } else {
    wake_at = std::min(wake_at, this->stream_started_at_ + this->stream_renew_after);
    wake_at = std::min(wake_at, this->stream_last_rx_ + this->stream_silence_timeout);
  }
  return wake_at;
}

void CarWorker::clear_stream_() {
  this->stream_recv_.reset();
  this->stream_subscribed_mask_ = 0;
  this->stream_acked_mask_ = 0;
  this->stream_stage_pending_ = 0;
  this->last_stream_ack_.clear();
  this->stream_ack_due_.reset();
#ifdef USE_TESLA_BLE_DEBUG
  this->emit_debug_stream_state_();
#endif
}

#ifdef USE_TESLA_BLE_DEBUG
void CarWorker::emit_debug_stream_state_() {
  const bool active = this->stream_recv_ != nullptr;
  std::string status;
  if (!this->streaming) {
    status = "disabled";
  } else if (!this->verified_) {
    status = "offline";
  } else if (!this->awake_) {
    status = "asleep";
  } else if (!this->should_stream_()) {
    status = "idle";
  } else {
    if (!active) {
      status = go::Now() < this->stream_retry_at_ ? "retry" : "starting";
    } else {
      const uint32_t target = this->streamable_mask_();
      if (this->stream_subscribed_mask_ != target) {
        status = "staging " + hex_mask(this->stream_subscribed_mask_) + "/" + hex_mask(target);
      } else if ((this->stream_acked_mask_ & target) != target) {
        status = "active " + hex_mask(target) + " ack=" + hex_mask(this->stream_acked_mask_ & target);
      } else {
        status = "active " + hex_mask(target);
      }
    }
    std::string reasons;
    const auto add = [&](bool flag, const char *name) {
      if (!flag)
        return;
      if (!reasons.empty())
        reasons += ',';
      reasons += name;
    };
    add(this->charging_, "chg");
    add(this->climate_active_, "cli");
    add(this->in_drive_, "drv");
    add(this->body_active_, "body");
    add(this->is_fast_polling_(), "fast");
    add(this->is_recently_changed_(), "chg5m");
    if (!reasons.empty())
      status += " (" + reasons + ")";
  }
  if (!this->debug_stream_state_sent_ || active != this->debug_stream_active_ || status != this->debug_stream_status_) {
    this->debug_stream_state_sent_ = true;
    this->debug_stream_active_ = active;
    this->debug_stream_status_ = status;
    this->events_->on_debug_stream_state(active, status);
  }
}
#endif

/// Acknowledges what arrived since the last ack, or repeats that one.
void CarWorker::send_stream_ack_(const Context &link, Vehicle &vehicle) {
  if (this->stream_ack_due_.has_value())
    this->last_stream_ack_ = stream_proto::encode_vehicle_data_ack(*this->stream_ack_due_);
  this->stream_ack_due_.reset();
  if (this->last_stream_ack_.empty())
    return;
  const bytes ack = this->last_stream_ack_;  // the timer may send another one meanwhile
  // VehicleDataAck is fire-and-forget: the car sends no reply and uses it as flow-control / keepalive credit.
  this->stream_next_keepalive_ = go::Now() + this->stream_keepalive_interval;  // also before, for the timer
  const auto ctx = Context::WithTimeout(link, this->answer_timeout);
  auto [recv, err] = vehicle.getReceiver(ctx, DomainInfotainment, ack, vehicle.authMethod);
  this->stream_next_keepalive_ = go::Now() + this->stream_keepalive_interval;
  if (err != nullptr) {
    LOG_WARNING("Stream VehicleDataAck failed: %s", err->String().c_str());
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_stream_error("ack: " + err->String());
#endif
  }
}

/// Sends a VehicleDataAck inside the car's ~5 s idle watchdog, unless one for something new was just sent.
void CarWorker::keep_stream_alive_(const Context &link, Vehicle &vehicle) {
  const auto next = go::Now() + this->stream_keepalive_interval;
  this->stream_next_keepalive_ = next;
  this->drain_stream_(link, vehicle);
  if (this->stream_recv_ != nullptr && this->stream_next_keepalive_ == next)
    this->send_stream_ack_(link, vehicle);
}

error CarWorker::send_subscribe_(const Context &link, const Context &poll, Vehicle &vehicle, uint32_t group_mask) {
  const auto ctx = Context::WithTimeout(poll, this->poll_timeout);
  if (error err = vehicle.StartSession(ctx, {DomainInfotainment}))
    return err;
  if (error err = this->wait_for_infotainment_(ctx, vehicle))
    return err;
  const int32_t duration_s = std::max<int32_t>(
      1, int32_t(std::chrono::duration_cast<std::chrono::seconds>(this->stream_duration).count()));
  const int32_t ping_s = std::max<int32_t>(
      1, int32_t(std::chrono::duration_cast<std::chrono::seconds>(this->stream_ping_period).count()));
  const bytes payload = stream_proto::encode_vehicle_data_subscription(duration_s, ping_s, group_mask);
  const auto attempt = Context::WithTimeout(ctx, this->answer_timeout);
  auto [recv, err] = vehicle.getReceiver(attempt, DomainInfotainment, payload, vehicle.authMethod);
  if (err != nullptr)
    return err;
  if (Select(vehicle.dispatcher.get(), recv->Recv(), attempt.Done()) == 1)
    return std::make_shared<protocol::CommandError>(attempt.Err(), true, true);
  const auto reply = recv->Recv().TryRecv();
  if (!reply.has_value())
    return protocol::ErrNotConnected;
  if (error reply_err = this->handle_stream_message_(link, vehicle, *reply))
    return reply_err;
  this->drain_stream_(link, vehicle);  // what the old subscription still pushed
  this->stream_recv_ = std::move(recv);
  this->stream_retry_at_ = {};  // the old one may have ended with an error meanwhile
  const auto now = go::Now();
  this->stream_started_at_ = now;
  this->stream_last_rx_ = now;
  this->stream_next_keepalive_ = now + this->stream_keepalive_interval;
  return nullptr;
}

void CarWorker::subscribe_failed_(const Context &poll, const char *what, const error &err) {
  if (poll.Err() != nullptr)
    return;  // interrupted by a command, so try again right after it
  LOG_INFO("Stream %s failed: %s", what, err->String().c_str());
  this->clear_stream_();
  this->stream_retry_at_ = go::Now() + this->stream_retry_delay;
#ifdef USE_TESLA_BLE_DEBUG
  this->events_->on_debug_stream_error(std::string(what) + ": " + err->String());
  this->emit_debug_stream_state_();
#endif
}

void CarWorker::cancel_stream_(const Context &poll, Vehicle &vehicle) {
  const bool was_active = this->stream_recv_ != nullptr;
  this->clear_stream_();
  if (!was_active || !this->awake_)
    return;
#ifdef USE_TESLA_BLE_DEBUG
  this->events_->on_debug_event("stream_cancel");
#endif
  const auto ctx = Context::WithTimeout(poll, this->answer_timeout);
  const bytes payload = stream_proto::encode_cancel_vehicle_data_subscription();
  auto [reply, err] = vehicle.Send(ctx, DomainInfotainment, payload, vehicle.authMethod);
  if (err != nullptr) {
    LOG_INFO("Stream cancel failed: %s", err->String().c_str());
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_stream_error("cancel: " + err->String());
#endif
  }
}

void CarWorker::maintain_stream_(const Context &link, const Context &poll, Vehicle &vehicle) {
  if (!this->should_stream_()) {
    if (this->stream_recv_ != nullptr)
      this->cancel_stream_(poll, vehicle);
#ifdef USE_TESLA_BLE_DEBUG
    this->emit_debug_stream_state_();
#endif
    return;
  }
  const auto now = go::Now();
  if (now < this->stream_retry_at_) {
#ifdef USE_TESLA_BLE_DEBUG
    this->emit_debug_stream_state_();
#endif
    return;
  }

  const uint32_t target = this->streamable_mask_();
  // Restart cleanly from stage 0 if the car stopped sending pushes and pings.
  if (this->stream_recv_ != nullptr && this->stream_subscribed_mask_ == target &&
      now - this->stream_last_rx_ >= this->stream_silence_timeout) {
    LOG_INFO("Stream silent, resubscribing");
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_stream_error("silence timeout");
#endif
    this->clear_stream_();
  }

  // Stage groups one at a time without cancelling in between so each initial snapshot fits under BLE MTU.
  const bool stage_timed_out = this->stream_recv_ != nullptr && this->stream_subscribed_mask_ != target &&
                               this->stream_stage_pending_ != 0 &&
                               (this->stream_acked_mask_ & this->stream_stage_pending_) == 0 &&
                               now >= this->stream_stage_deadline_;
  const bool stage_ready = this->stream_recv_ == nullptr ||
                           (this->stream_subscribed_mask_ != target &&
                            (this->stream_stage_pending_ == 0 ||
                             (this->stream_acked_mask_ & this->stream_stage_pending_) != 0 || stage_timed_out));
  if (stage_ready) {
#ifdef USE_TESLA_BLE_DEBUG
    if (stage_timed_out)
      this->events_->on_debug_event("stream_stage_timeout " + hex_mask(this->stream_stage_pending_));
#endif
    uint32_t next_bit = 0;
    for (const auto category : stream_proto::kStreamOrder) {
      const uint32_t bit = stream_proto::category_bit(category);
      if ((target & bit) != 0 && (this->stream_subscribed_mask_ & bit) == 0) {
        next_bit = bit;
        break;
      }
    }
    if (next_bit != 0) {
      const uint32_t next_mask = this->stream_subscribed_mask_ | next_bit;
      if (error err = this->send_subscribe_(link, poll, vehicle, next_mask)) {
        this->subscribe_failed_(poll, "subscribe", err);
        return;
      }
      this->stream_subscribed_mask_ = next_mask;
      this->stream_stage_pending_ = (this->stream_acked_mask_ & next_bit) != 0 ? 0 : next_bit;
      this->stream_stage_deadline_ = go::Now() + this->stream_stage_timeout;
#ifdef USE_TESLA_BLE_DEBUG
      this->events_->on_debug_event("stream_stage " + hex_mask(next_mask) + "/" + hex_mask(target));
      this->emit_debug_stream_state_();
#endif
      this->drain_stream_(link, vehicle);
      return;
    }
  }

  // Renew in place before the car's 10-minute subscription cap expires.
  if (this->stream_recv_ != nullptr && this->stream_subscribed_mask_ == target &&
      now - this->stream_started_at_ >= this->stream_renew_after) {
    if (error err = this->send_subscribe_(link, poll, vehicle, target)) {
      this->subscribe_failed_(poll, "renew", err);
      return;
    }
    this->stream_stage_pending_ = 0;
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_event("stream_renew " + hex_mask(target));
    this->emit_debug_stream_state_();
#endif
    this->drain_stream_(link, vehicle);
    return;
  }
#ifdef USE_TESLA_BLE_DEBUG
  this->emit_debug_stream_state_();
#endif
}

error CarWorker::handle_stream_message_(const Context &link, Vehicle &vehicle,
                                        const universal::RoutableMessage &message) {
  if (error err = protocol::GetError(message))
    return err;
  const ByteView payload = universal::GetProtobufMessageAsBytes(message);
  if (payload.empty())
    return nullptr;
  if ((message.flags & 0x08) != 0) {
    LOG_WARNING("Ignoring compressed stream payload (%u B)", unsigned(payload.size()));
#ifdef USE_TESLA_BLE_DEBUG
    this->events_->on_debug_stream_error("compressed payload (" + std::to_string(payload.size()) + " B)");
#endif
    return nullptr;
  }
  if (const std::string sub_err = stream_proto::subscription_response_error(payload); !sub_err.empty()) {
    return std::make_shared<protocol::NominalError>(
        protocol::NewError("subscription error: " + sub_err, false, false));
  }
  auto response = std::make_shared<carserver::Response>();  // over 2 KB, so never on the stack
  if (error err = proto::Unmarshal(payload, response.get()))
    return err;
  if (response->has_actionStatus &&
      response->actionStatus.result == CarServer_OperationStatus_E_OPERATIONSTATUS_ERROR) {
    std::string reason = "unspecified error";
    const auto &status = response->actionStatus;
    if (status.has_result_reason && status.result_reason.which_reason == CarServer_ResultReason_plain_text_tag &&
        status.result_reason.reason.plain_text != nullptr)
      reason = status.result_reason.reason.plain_text;
    return std::make_shared<protocol::NominalError>(protocol::NewError("car rejected stream: " + reason, false, false));
  }

  const auto now = go::Now();
  this->stream_last_rx_ = now;
  if (response->which_response_msg == CarServer_Response_ping_tag) {
    this->send_stream_ack_(link, vehicle);
    return nullptr;
  }
  if (response->which_response_msg != CarServer_Response_vehicleData_tag)
    return nullptr;

  const auto &vd = response->response_msg.vehicleData;
  auto shared_vd = std::shared_ptr<const VehicleData>(response, &response->response_msg.vehicleData);
  const auto dispatch = [&](bool present, StateCategory category) {
    if (!present)
      return;
    const uint32_t bit = stream_proto::category_bit(category);
    this->stream_acked_mask_ |= bit;
    if (this->stream_stage_pending_ == bit)
      this->stream_stage_pending_ = 0;
    if (!this->groups[size_t(category)].enabled)
      return;
    this->update_activity_(category, &vd);
    this->groups[size_t(category)].last = now;
    if (this->changed_ == category)
      this->changed_.reset();
    this->events_->on_vehicle_data(category, shared_vd);
  };

  dispatch(vd.has_charge_state, StateCategory::Charge);
  dispatch(vd.has_climate_state, StateCategory::Climate);
  dispatch(vd.has_drive_state, StateCategory::Drive);
  dispatch(vd.has_location_state, StateCategory::Location);
  dispatch(vd.has_closures_state, StateCategory::Closures);
  dispatch(vd.has_charge_schedule_state, StateCategory::ChargeSchedule);
  dispatch(vd.has_preconditioning_schedule_state, StateCategory::PreconditioningSchedule);

  auto ack = this->stream_ack_due_.value_or(Stream_VehicleDataAck{});
  if (stream_proto::add_to_ack(vd, ack))
    this->stream_ack_due_ = ack;
#ifdef USE_TESLA_BLE_DEBUG
  this->events_->on_debug_stream_push();
  this->emit_debug_stream_state_();
  this->events_->on_debug_worker_heartbeat();
#endif
  return nullptr;
}

/// Handles what has arrived, and acknowledges all of it at once, because every ack takes about 0.2 s to send.
void CarWorker::drain_stream_(const Context &link, Vehicle &vehicle) {
  while (this->stream_recv_ != nullptr) {
    const auto msg = this->stream_recv_->Recv().TryRecv();
    if (!msg.has_value())
      break;
    if (error err = this->handle_stream_message_(link, vehicle, *msg)) {
      LOG_INFO("Stream error: %s", err->String().c_str());
      this->clear_stream_();
      this->stream_retry_at_ = go::Now() + this->stream_retry_delay;
#ifdef USE_TESLA_BLE_DEBUG
      this->events_->on_debug_stream_error("rx: " + err->String());
      this->emit_debug_stream_state_();
#endif
      return;
    }
  }
  if (this->stream_ack_due_.has_value())
    this->send_stream_ack_(link, vehicle);
}

}  // namespace esphome::tesla_ble
