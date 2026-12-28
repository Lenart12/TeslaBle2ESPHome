#pragma once
// Small stand-ins for the parts of Go that vehicle-command relies on: time, error, context, chan and select.
// Everything here is used by one worker thread per car; other threads only push into channels or cancel contexts.

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace tesla {

using bytes = std::vector<uint8_t>;
using ByteView = std::span<const uint8_t>;  // data() == nullptr stands for Go's nil slice

inline ByteView AsBytes(const std::string &s) { return {reinterpret_cast<const uint8_t *>(s.data()), s.size()}; }
inline bool Equal(ByteView a, ByteView b) {
  return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size()) == 0);
}
/// "%02x" of a byte slice
std::string Hex(ByteView data);

// ---- error ----

class Error;
using error = std::shared_ptr<const Error>;  // nullptr is Go's nil

/// Base of every error. RTTI is off on ESPHome, so types identify themselves for errors::As.
class Error {
 public:
  virtual ~Error() = default;
  virtual std::string String() const = 0;  // Go: Error()
  virtual error Unwrap() const { return nullptr; }
  /// Returns this object as the type identified by id, or nullptr if it is not one.
  virtual const void *As(const void *id) const { return nullptr; }
};

namespace errors {
error New(std::string message);
/// fmt.Errorf("<message>: %w", err)
error Wrap(std::string message, error err);
bool Is(error err, const error &target);
/// Finds the first error in the chain that is a T. T needs a static TypeID().
template<typename T> const T *As(const error &err) {
  for (error e = err; e != nullptr; e = e->Unwrap()) {
    if (const void *found = e->As(T::TypeID()))
      return static_cast<const T *>(found);
  }
  return nullptr;
}
}  // namespace errors

// ---- time ----

namespace go {

using Duration = std::chrono::nanoseconds;
using Time = std::chrono::time_point<std::chrono::steady_clock, Duration>;
using std::chrono::hours;
using std::chrono::milliseconds;
using std::chrono::minutes;
using std::chrono::seconds;

inline Time Now() { return std::chrono::time_point_cast<Duration>(std::chrono::steady_clock::now()); }
inline Duration Since(Time t) { return Now() - t; }

/// Guards every channel and context.
// ponytail: one process-wide lock, so cars wake each other up needlessly; use one per car if that ever shows up
std::mutex &Mutex();
std::condition_variable &Wake();

// ---- context ----

extern const error Canceled;
extern const error DeadlineExceeded;

class Context {
 public:
  static Context Background() { return Context(std::make_shared<State>()); }
  static Context WithTimeout(const Context &parent, Duration timeout);
  static Context WithCancel(const Context &parent);

  /// Safe to call from any thread.
  void Cancel() const;
  error Err() const;
  std::optional<Time> Deadline() const { return this->state_->deadline; }

  struct DoneCase {
    const Context *ctx;
    bool Ready() const { return this->ctx->Err_() != nullptr; }
    Time WakeAt() const { return this->ctx->Deadline().value_or(Time::max()); }
  };
  DoneCase Done() const { return {this}; }

 protected:
  struct State {
    std::shared_ptr<State> parent;
    std::optional<Time> deadline;
    bool canceled{false};
  };
  explicit Context(std::shared_ptr<State> state) : state_(std::move(state)) {}
  error Err_() const;  // caller holds Mutex()
  std::shared_ptr<State> state_;
};

// ---- channels and select ----

template<typename T> class Chan {
 public:
  explicit Chan(size_t capacity) : capacity_(capacity) {}

  /// select { case ch <- value: ... default: return false }
  bool TrySend(T &&value) {
    {
      std::lock_guard<std::mutex> lock(Mutex());
      if (this->closed_ || this->queue_.size() >= this->capacity_)
        return false;
      this->queue_.push_back(std::move(value));
    }
    Wake().notify_all();
    return true;
  }
  /// Takes the next value without waiting. Use after select() picked this channel.
  std::optional<T> TryRecv() {
    std::lock_guard<std::mutex> lock(Mutex());
    if (this->queue_.empty())
      return std::nullopt;
    std::optional<T> value(std::move(this->queue_.front()));
    this->queue_.pop_front();
    return value;
  }
  void Close() {
    {
      std::lock_guard<std::mutex> lock(Mutex());
      this->closed_ = true;
    }
    Wake().notify_all();
  }
  void Clear() {
    std::lock_guard<std::mutex> lock(Mutex());
    this->queue_.clear();
  }

  // The caller of these two holds Mutex()
  bool Ready() const { return this->closed_ || !this->queue_.empty(); }
  bool HasItems() const { return !this->queue_.empty(); }
  Time WakeAt() const { return Time::max(); }

 protected:
  std::list<T> queue_;  // a deque takes 0.5 KB even when it is empty
  size_t capacity_;
  bool closed_{false};
};

struct Empty {};

/// case <-time.After(d)
struct After {
  explicit After(Duration d) : at(Now() + d) {}
  bool Ready() const { return Now() >= this->at; }
  Time WakeAt() const { return this->at; }
  Time at;
};

/// Work that select() does while it waits. This replaces Tesla's listener goroutine.
class Pump {
 public:
  virtual ~Pump() = default;
  /// Handles one incoming message. Returns false if there was none.
  virtual bool ProcessNext() = 0;
  /// True if a message is waiting. The caller holds Mutex().
  virtual bool Pending() const = 0;
  /// When ProcessNext() has something to do even without a message.
  virtual Time WakeAt() const { return Time::max(); }
};

/// Work that has to be done on time, also while select() waits for something else.
class Timer {
 public:
  virtual ~Timer() = default;
  virtual Time WakeAt() const = 0;
  /// Called once WakeAt() has passed. It has to move WakeAt() before it waits for anything itself.
  virtual void Fire() = 0;
};

/// Waits until one case is ready and returns its index. If several are ready, the first one wins.
template<typename... Cases> int Select(Pump *pump, const Cases &...cases) {
  // Slices the wait, because the platform may measure it with the wall clock, which SNTP can move
  constexpr Duration MAX_SLICE = milliseconds(1000);
  while (true) {
    while (pump != nullptr && pump->ProcessNext()) {
    }
    std::unique_lock<std::mutex> lock(Mutex());
    int index = 0, ready = -1;
    ((ready < 0 && cases.Ready() ? void(ready = index) : void(), index++), ...);
    if (ready >= 0)
      return ready;
    if (pump != nullptr && pump->Pending())
      continue;  // arrived after ProcessNext() looked
    Time wake = Now() + MAX_SLICE;
    if (pump != nullptr)
      wake = std::min(wake, pump->WakeAt());
    ((wake = std::min(wake, cases.WakeAt())), ...);
    Wake().wait_until(lock, wake);
  }
}

}  // namespace go
}  // namespace tesla
