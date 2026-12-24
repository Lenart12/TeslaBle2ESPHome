#include "go/go.h"

namespace tesla {

std::string Hex(ByteView data) {
  static constexpr char DIGITS[] = "0123456789abcdef";
  std::string out;
  out.reserve(data.size() * 2);
  for (uint8_t b : data) {
    out.push_back(DIGITS[b >> 4]);
    out.push_back(DIGITS[b & 0xF]);
  }
  return out;
}

namespace errors {

namespace {
class StringError : public Error {
 public:
  StringError(std::string message, error wrapped) : message_(std::move(message)), wrapped_(std::move(wrapped)) {}
  std::string String() const override {
    return this->wrapped_ == nullptr ? this->message_ : this->message_ + ": " + this->wrapped_->String();
  }
  error Unwrap() const override { return this->wrapped_; }

 protected:
  std::string message_;
  error wrapped_;
};
}  // namespace

error New(std::string message) { return std::make_shared<StringError>(std::move(message), nullptr); }
error Wrap(std::string message, error err) { return std::make_shared<StringError>(std::move(message), std::move(err)); }

bool Is(error err, const error &target) {
  for (; err != nullptr; err = err->Unwrap()) {
    if (err == target)
      return true;
  }
  return target == nullptr;
}

}  // namespace errors

namespace go {

std::mutex &Mutex() {
  static std::mutex mutex;
  return mutex;
}

std::condition_variable &Wake() {
  static std::condition_variable wake;
  return wake;
}

const error Canceled = errors::New("context canceled");
const error DeadlineExceeded = errors::New("context deadline exceeded");

Context Context::WithTimeout(const Context &parent, Duration timeout) {
  Context ctx = WithCancel(parent);
  const Time deadline = Now() + timeout;
  if (!ctx.state_->deadline.has_value() || deadline < *ctx.state_->deadline)
    ctx.state_->deadline = deadline;
  return ctx;
}

Context Context::WithCancel(const Context &parent) {
  auto state = std::make_shared<State>();
  state->parent = parent.state_;
  state->deadline = parent.state_->deadline;
  return Context(std::move(state));
}

void Context::Cancel() const {
  {
    std::lock_guard<std::mutex> lock(Mutex());
    this->state_->canceled = true;
  }
  Wake().notify_all();
}

error Context::Err() const {
  std::lock_guard<std::mutex> lock(Mutex());
  return this->Err_();
}

error Context::Err_() const {
  for (const State *state = this->state_.get(); state != nullptr; state = state->parent.get()) {
    if (state->canceled)
      return Canceled;
  }
  if (this->state_->deadline.has_value() && Now() >= *this->state_->deadline)
    return DeadlineExceeded;
  return nullptr;
}

}  // namespace go
}  // namespace tesla
