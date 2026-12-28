#include "car_worker.h"

#include "go/log.h"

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

static std::string describe(const char *what, const error &err) {
  return std::string(what) + ": " + (errors::Is(err, go::DeadlineExceeded) ? ERR_TOO_LATE : err)->String();
}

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

void CarWorker::link_up(int mtu) {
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
                       if (err == nullptr)
                         this->car_key.clear();
                       return err;
                     }});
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
  error err = this->prepare_key_();
  if (err == nullptr)
    std::tie(vehicle, err) = vehicle::NewVehicle(&this->conn_, this->key_);
  if (err == nullptr) {
    vehicle->dispatcher->SetBroadcastHandler(
        [this](const universal::RoutableMessage &message) { this->on_broadcast_(message); });
    err = vehicle->Connect(link);
  }
  if (err != nullptr) {
    this->events_->on_poll_error(describe("Connect", err));
    this->client_->CancelConnection();
    Select(nullptr, link.Done());
    return;
  }

  int failures = 0;
  go::Time retry_at{};
  this->body.last.reset();
  this->broadcast_poll_at_.reset();
  this->broadcast_wake_.Clear();
  while (true) {
    // The library keeps a session even if the car doesn't know the key, and the next poll would mistake it for a good one
    if (errors::Is(err, protocol::ErrKeyNotPaired))
      vehicle->dispatcher->ClearSessions();
    // Created before looking at the queue, so that a command always cancels the poll or is seen first
    const auto poll = Context::WithCancel(link);
    this->set_poll_context_(poll);
    const auto next = std::max(retry_at, this->next_poll_());
    if (!this->pending_.has_value()) {
      if (Select(vehicle->dispatcher.get(), link.Done(), this->operations_, this->broadcast_wake_,
                 After(next - go::Now())) == 0)
        return;
      this->broadcast_wake_.Clear();
      this->pending_ = this->operations_.TryRecv();
    }

    if (this->pending_.has_value()) {
      bool sent = false;
      err = this->execute_(link, *vehicle, *this->pending_, &sent);
      if (err != nullptr) {
        const bool lost = link.Err() != nullptr;
        if (lost && !(sent && protocol::MayHaveSucceeded(err)))
          return;  // the car can't have run it yet, so the next link can
        this->events_->on_command_error(describe(this->pending_->name, lost ? ERR_LINK_LOST : err));
      }
      if (this->pending_->group.has_value()) {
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
error CarWorker::repeat_(const Context &ctx, go::Duration timeout, go::Duration pause,
                         const std::function<error(const Context &)> &ask) {
  while (true) {
    const auto attempt = Context::WithTimeout(ctx, timeout);
    const error err = ask(attempt);
    if (err == nullptr || is_refusal(err) || (attempt.Err() == nullptr && !protocol::MayHaveSucceeded(err)))
      return err;
    if (Select(nullptr, ctx.Done(), After(pause)) == 0)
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
  if (error err = this->repeat_(ctx, this->answer_timeout, this->retry_delay, [&](const Context &attempt) {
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
  const error err = this->repeat_(ctx, this->ready_timeout, {}, [&](const Context &attempt) { return vehicle.Ping(attempt); });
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
    for (const auto &group : this->groups) {
      if (group.enabled)
        next = std::min(next, group.due(this->charging_, fast));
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
  if (error err = this->repeat_(ctx, this->answer_timeout, this->retry_delay, [&](const Context &attempt) {
        auto [value, valueErr] = vehicle.BodyControllerState(attempt);
        status = std::move(value);
        return valueErr;
      }))
    return err;
  if (!status.has_value())
    return protocol::ErrBadResponse;
  *reachable = true;
  this->lost_at_.reset();
  this->body.last = start;
  this->last_body_status_ = *status;
  this->events_->on_body_status(&*status);
  this->set_connected_(true);

  const bool awake = status->vehicleSleepStatus == VCSEC_VehicleSleepStatus_E_VEHICLE_SLEEP_STATUS_AWAKE;
  if (awake && !this->awake_) {
    this->start_fast_polling_();
    for (auto &group : this->groups)
      group.last.reset();
  }
  if (!awake && this->awake_ && this->unknown_while_asleep)
    this->forget_groups_();
  this->awake_ = awake;
  if (!awake) {  // the groups can't be read without waking it
    this->charging_ = false;
    this->infotainment_ready_ = false;
    return nullptr;
  }

  const bool fast = this->is_fast_polling_();
  const size_t first = this->changed_.has_value() ? size_t(*this->changed_) : 0;
  for (size_t n = 0; n < this->groups.size(); n++) {
    const size_t i = n == 0 ? first : n <= first ? n - 1 : n;
    auto &group = this->groups[i];
    if (!group.enabled || group.due(this->charging_, fast) > start)
      continue;
    if (error sessionErr = vehicle.StartSession(ctx, {DomainInfotainment}))
      return sessionErr;
    if (error readyErr = this->wait_for_infotainment_(ctx, vehicle))
      return readyErr;
    const auto category = StateCategory(i);
    std::shared_ptr<const VehicleData> data;
    const auto limit = Context::WithTimeout(ctx, 2 * this->answer_timeout + this->retry_delay);  // asks twice
    const error dataErr = this->repeat_(limit, this->answer_timeout, this->retry_delay, [&](const Context &attempt) {
      auto [value, valueErr] = vehicle.GetState(attempt, category);
      data = std::move(value);
      return valueErr;
    });
    if (dataErr != nullptr) {
      if (ctx.Err() != nullptr || (limit.Err() == nullptr && !is_refusal(dataErr)))
        return dataErr;
      LOG_INFO("No data for category %d: %s", int(i), dataErr->String().c_str());  // but the others may still work
    }
    if (category == StateCategory::Charge)
      this->charging_ = data != nullptr && data->charge_state.has_charging_state &&
                        data->charge_state.charging_state.which_type == CarServer_ChargeState_ChargingState_Charging_tag;
    group.last = start;
    if (this->changed_ == category)
      this->changed_.reset();
    this->events_->on_vehicle_data(category, std::move(data));
  }
  return nullptr;
}

void CarWorker::set_connected_(bool connected) {
  if (this->connected_ == connected)
    return;
  this->connected_ = connected;
  if (connected) {
    this->start_fast_polling_();
  } else {
    this->awake_ = this->charging_ = this->infotainment_ready_ = false;
    this->last_body_status_.reset();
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
  auto from_vcsec = std::make_unique<vcsec::FromVCSECMessage>();
  if (proto::Unmarshal(universal::GetProtobufMessageAsBytes(message), from_vcsec.get()) != nullptr)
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
}

}  // namespace esphome::tesla_ble
