#pragma once
// Everything that talks to the car: sessions, polling, commands and errors. It runs on its own thread, because the
// library blocks while it waits. It doesn't use ESPHome, so lib/vehicle-command/test can run it on a PC.

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "passive_auth.pb.h"
#include "pkg/connector/ble/ble.h"
#include "pkg/vehicle/vehicle.h"
#include "poll_group.h"
#include "stream.pb.h"

namespace esphome::tesla_ble {

using ::tesla::ByteView;
using ::tesla::bytes;
using ::tesla::error;
using ::tesla::go::Context;
using ::tesla::vehicle::StateCategory;
using ::tesla::vehicle::Vehicle;
using VehicleData = ::tesla::carserver::VehicleData;
using BodyStatus = VCSEC_VehicleStatus;

/// What has to be ready in the car before a command can run.
enum class Target : uint8_t {
  LINK,          // the BLE link, without a session
  BODY,          // works while the car sleeps
  INFOTAINMENT,  // wakes the car
};

/// Something to do with the car. `name` has to be a literal.
struct Operation {
  const char *name;
  Target target;
  std::function<error(Vehicle &, const Context &)> run;
  std::optional<StateCategory> group{};  // what it changes, which is read first afterwards
  ::tesla::go::Time deadline{};  // set by send()
};

/// Results, called on the worker's thread.
class CarEvents {
 public:
  virtual ~CarEvents() = default;
  /// The car answered over a secure session, or it was lost.
  virtual void on_car_connected(bool connected) = 0;
  /// nullptr means unknown.
  virtual void on_body_status(const BodyStatus *status) = 0;
  /// nullptr means unknown.
  virtual void on_vehicle_data(StateCategory category, std::shared_ptr<const VehicleData> data) = 0;
  virtual void on_poll_success() = 0;
  /// Repeats for as long as polling fails.
  virtual void on_poll_error(const std::string &message) = 0;
  virtual void on_command_error(const std::string &message) = 0;
  /// Called once if there was no key yet.
  virtual void on_new_key(const bytes &key) = 0;
  /// The first session after pairing: from now on, only this car is trusted.
  virtual void on_car_key(const bytes &key) = 0;
  /// Monotonic high-water mark for the legacy VCSEC passive-entry counter.
  virtual void on_legacy_counter(uint32_t counter) {}
#ifdef USE_TESLA_BLE_DEBUG
  virtual void on_debug_event(const std::string &event) {}
  virtual void on_debug_error(const std::string &error) {}
  virtual void on_debug_stream_state(bool active, const std::string &status) {}
  virtual void on_debug_stream_push() {}
  virtual void on_debug_stream_error(const std::string &error) {}
  virtual void on_debug_ble_link(bool up, int mtu) {}
  virtual void on_debug_passive_counter(uint32_t counter) {}
  virtual void on_debug_worker_heartbeat() {}
#endif
};

class CarWorker {
 public:
  CarWorker(const std::string &vin, ::tesla::ble::Client *client, CarEvents *events)
      : client_(client), events_(events), conn_(vin, client) {}

  // Set before run()
  PollGroup body;  // the only one that is read while the car sleeps, and read along with every other one
  std::array<PollGroup, size_t(StateCategory::ParentalControls) + 1> groups;  // by StateCategory
  ::tesla::go::Duration fast_time{std::chrono::seconds(60)};  // after the car arrives, wakes up or gets a command
  bool unknown_while_asleep{false};  // what isn't read during sleep
  bool streaming{false};  // live CarServer pushes while awake and active; cancelled when idle so the car sleeps
  bytes stored_key;
  bytes car_key;  // the public key of the car's body controller, or empty to trust the next car
  uint32_t legacy_counter{0};  // high-water mark for legacy VCSEC passive-entry counter
  Keys_Role role{Keys_Role_ROLE_DRIVER};
  ::tesla::go::Duration offline_delay{std::chrono::seconds(2)};     // without a beacon, which the car sends all the time
  ::tesla::go::Duration connect_timeout{std::chrono::seconds(20)};  // once there is a beacon
  ::tesla::go::Duration retry_delay{std::chrono::seconds(1)};
  ::tesla::go::Duration answer_timeout{std::chrono::seconds(5)};  // before asking again
  ::tesla::go::Duration ready_timeout{std::chrono::seconds(1)};   // the same, while infotainment is starting
  ::tesla::go::Duration unpaired_interval{std::chrono::seconds(10)};
  ::tesla::go::Duration poll_timeout{std::chrono::seconds(20)};
  ::tesla::go::Duration command_timeout{std::chrono::seconds(30)};  // until it is sent, with waiting in the queue
  ::tesla::go::Duration result_timeout{std::chrono::seconds(10)};   // after that. The others in the queue wait for it
  ::tesla::go::Duration broadcast_cooldown{std::chrono::seconds(1)};
  ::tesla::go::Duration stream_duration{std::chrono::seconds(600)};
  ::tesla::go::Duration stream_renew_after{std::chrono::seconds(540)};
  ::tesla::go::Duration stream_ping_period{std::chrono::seconds(30)};
  ::tesla::go::Duration stream_keepalive_interval{std::chrono::seconds(3)};  // the car gives up after 5 s
  ::tesla::go::Duration stream_stage_timeout{std::chrono::seconds(3)};
  ::tesla::go::Duration stream_silence_timeout{std::chrono::seconds(45)};
  ::tesla::go::Duration stream_retry_delay{std::chrono::seconds(30)};
  ::tesla::go::Duration stream_change_duration{std::chrono::minutes(5)};  // after waking up, or a body change

  // Called from the main loop
  void beacon() { this->beacons_.TrySend(true); }  // while there is no link
  void link_up(int mtu);
  void link_down();
  void receive(ByteView data) { this->conn_.rx(data); }
  /// Queues a command and interrupts polling. Returns false if too many are waiting.
  bool send(Operation &&operation);
  bool pair();
  /// Enables or disables answering the car's passive-entry authentication requests.
  void set_passive_entry(bool enabled);

  /// The thread's body. Returns only after stop().
  void run();
  void stop();

 protected:
  std::optional<Context> wait_for_link_();
  void serve_(const Context &link);
  error prepare_key_();
  error start_body_session_(const Context &ctx, Vehicle &vehicle);
  error repeat_(const Context &ctx, Vehicle &vehicle, ::tesla::go::Duration timeout, ::tesla::go::Duration pause,
                const std::function<error(const Context &)> &ask);
  error prepare_(const Context &ctx, Vehicle &vehicle, Target target);
  error execute_(const Context &link, Vehicle &vehicle, const Operation &operation, bool *sent);
  error wait_for_infotainment_(const Context &ctx, Vehicle &vehicle);
  error wake_(const Context &ctx, Vehicle &vehicle);
  error poll_(const Context &poll, Vehicle &vehicle, bool *reachable);
  void start_fast_polling_();
  bool is_fast_polling_() const { return ::tesla::go::Now() < this->fast_until_; }
  bool is_recently_changed_() const { return ::tesla::go::Now() < this->stream_change_until_; }
  ::tesla::go::Time next_poll_() const;
  void set_connected_(bool connected);
  void forget_groups_();
  void set_poll_context_(const Context &ctx);
  void cancel_poll_();
  void on_broadcast_(const ::tesla::universal::RoutableMessage &message);
  bool handle_passive_vcsec_(ByteView raw);
  bool has_fresh_token_() const;
  ::tesla::go::Time next_passive_wake_() const;
  error ensure_legacy_session_(Vehicle &vehicle);
  bool sync_legacy_counter_(const Context &link, Vehicle &vehicle);
  error send_passive_response_(const Context &ctx, PassiveAuth_AuthenticationLevel level,
                               PassiveAuth_AuthenticationRejection rejection, PassiveAuth_SignatureType sig_type,
                               ByteView token_aad);
  void maintain_passive_entry_(const Context &link, Vehicle &vehicle);
  void invalidate_verification_(Vehicle &vehicle);
  uint32_t streamable_mask_() const;
  bool should_stream_() const;
  bool is_group_streamed_(StateCategory category) const;
  ::tesla::go::Time group_due_(StateCategory category) const;
  void update_activity_(StateCategory category, const VehicleData *data);
  ::tesla::go::Time next_stream_wake_(::tesla::go::Time poll_at) const;
  void maintain_stream_(const Context &link, const Context &poll, Vehicle &vehicle);
  error send_subscribe_(const Context &link, const Context &poll, Vehicle &vehicle, uint32_t group_mask);
  void subscribe_failed_(const Context &poll, const char *what, const error &err);
  void cancel_stream_(const Context &poll, Vehicle &vehicle);
  void keep_stream_alive_(const Context &link, Vehicle &vehicle);
  error handle_stream_message_(const Context &link, Vehicle &vehicle,
                               const ::tesla::universal::RoutableMessage &message);
  void drain_stream_(const Context &link, Vehicle &vehicle);
  void send_stream_ack_(const Context &link, Vehicle &vehicle);
  void clear_stream_();
#ifdef USE_TESLA_BLE_DEBUG
  void emit_debug_stream_state_();
#endif

  /// Runs stream keepalives and passive-entry responses while the worker waits for a slow poll or command.
  struct WorkerTimer : ::tesla::go::Timer {
    WorkerTimer(CarWorker *worker, const Context &link, Vehicle &vehicle)
        : worker(worker), link(link), vehicle(vehicle) {}
    ::tesla::go::Time WakeAt() const override {
      if (this->firing)
        return ::tesla::go::Time::max();
      const auto stream_at =
          this->worker->stream_recv_ != nullptr ? this->worker->stream_next_keepalive_ : ::tesla::go::Time::max();
      return std::min(stream_at, this->worker->next_passive_wake_());
    }
    void Fire() override {
      this->firing = true;  // sending can wait too, and must not start another one inside
      if (this->worker->stream_recv_ != nullptr && ::tesla::go::Now() >= this->worker->stream_next_keepalive_)
        this->worker->keep_stream_alive_(this->link, this->vehicle);
      if (::tesla::go::Now() >= this->worker->next_passive_wake_())
        this->worker->maintain_passive_entry_(this->link, this->vehicle);
      this->firing = false;
    }
    CarWorker *worker;
    const Context &link;
    Vehicle &vehicle;
    bool firing{false};
  };

  ::tesla::ble::Client *client_;
  CarEvents *events_;
  ::tesla::ble::Connection conn_;
  ::tesla::go::Chan<Context> links_{1};
  ::tesla::go::Chan<bool> beacons_{1};
  ::tesla::go::Chan<Operation> operations_{12};
  ::tesla::go::Chan<::tesla::go::Empty> broadcast_wake_{1};
  ::tesla::go::Chan<::tesla::universal::RoutableMessage> no_stream_{1};
  std::atomic<bool> passive_entry_{false};
  std::atomic<bool> passive_prompt_pending_{false};
  std::atomic<bool> passive_revoke_pending_{false};
  Context stop_{Context::WithCancel(Context::Background())};
  Context link_{Context::Background()};  // main loop only
  std::mutex poll_mutex_;
  Context poll_context_{Context::Background()};

  // Worker only
  std::shared_ptr<::tesla::authentication::NativeECDHKey> key_;
  std::optional<Operation> pending_;                // runs first on the next link
  std::optional<StateCategory> changed_;            // by the last command, and not read since
  std::optional<::tesla::go::Time> lost_at_;        // the first lost link since the car last answered
  ::tesla::go::Time offline_at_{};
  bool connected_{false};
  bool awake_{false};
  bool verified_{false};  // the paired car has answered on this link
  bool infotainment_ready_{false};  // after the car wakes up, it ignores commands for a while
  bool charging_{false};
  bool climate_active_{false};
  bool in_drive_{false};
  bool body_active_{false};
  ::tesla::go::Time fast_until_{};
  std::optional<BodyStatus> last_body_status_;          // kept while the car is away
  std::optional<::tesla::go::Time> broadcast_poll_at_;  // when to check what a broadcast said
  std::optional<::tesla::go::Time> last_broadcast_poll_;
  std::shared_ptr<::tesla::protocol::Receiver> stream_recv_;
  uint32_t stream_subscribed_mask_{0};
  uint32_t stream_acked_mask_{0};
  uint32_t stream_stage_pending_{0};
  bytes last_stream_ack_;                                // repeated when nothing new arrives
  std::optional<Stream_VehicleDataAck> stream_ack_due_;  // for everything that arrived since
  ::tesla::go::Time stream_started_at_{};
  ::tesla::go::Time stream_last_rx_{};
  ::tesla::go::Time stream_next_keepalive_{};
  ::tesla::go::Time stream_stage_deadline_{};
  ::tesla::go::Time stream_retry_at_{};
  ::tesla::go::Time stream_change_until_{};

  // Passive-entry state (worker only)
  enum class PassiveAction : uint8_t { NONE, TOKEN, PROMPT, REVOKE };
  std::shared_ptr<::tesla::authentication::NativeSession> legacy_session_;
  bytes legacy_key_id_;
  uint32_t legacy_counter_{0};
  uint32_t legacy_counter_persisted_{0};
  bool legacy_counter_synced_{false};
  bool passive_used_on_link_{false};
  bytes last_auth_token_;
  bytes last_answered_token_;
  PassiveAuth_AuthenticationLevel last_auth_level_{PassiveAuth_AuthenticationLevel_AUTHENTICATION_LEVEL_NONE};
  ::tesla::go::Time last_auth_rx_at_{};
  ::tesla::go::Time legacy_passive_retry_at_{};
  PassiveAction last_passive_action_{PassiveAction::NONE};
  uint8_t passive_iv_retry_count_{0};
  bool auth_request_pending_{false};
#ifdef USE_TESLA_BLE_DEBUG
  std::atomic<int> debug_last_mtu_{0};
  bool debug_stream_state_sent_{false};
  bool debug_stream_active_{false};
  std::string debug_stream_status_;
#endif
};

}  // namespace esphome::tesla_ble
