#include "internal/dispatcher/session.h"

#include "go/log.h"
#include "pkg/protocol/error.h"

namespace tesla::dispatcher {

namespace {
constexpr go::Duration defaultExpiration = go::seconds(5);
}  // namespace

error session::decrypt(universal::RoutableMessage *message, receiver *handler) {
  if (this->ctx == nullptr)
    return protocol::ErrNoDecryptionContext;  // Go would crash here
  auto [counter, err] = this->ctx->Decrypt(message, handler->requestID);
  if (err != nullptr)
    return err;
  if (!handler->antireplay.Update(counter))
    return protocol::ErrReplayedResponse;
  return nullptr;
}

error session::authorize(const go::Context &ctx, go::Pump *pump, universal::RoutableMessage *command) {
  go::Duration lifetime = defaultExpiration;
  if (const auto deadline = ctx.Deadline())
    lifetime = *deadline - go::Now();
  while (true) {
    if (go::Select(pump, ctx.Done(), this->readySignal) == 0)
      return ctx.Err();
    const error err = this->ctx->Encrypt(command, lifetime);
    if (err == nullptr)
      return nullptr;
    // Retry until caller cancels context. Go spins here, which would starve a microcontroller.
    LOG_WARNING("Could not authorize command: %s", err->String().c_str());
    go::Select(pump, ctx.Done(), go::After(go::milliseconds(100)));
  }
}

error session::processHello(ByteView challenge, ByteView info, ByteView tag) {
  if (this->ctx == nullptr) {
    auto [signer, err] = authentication::NewAuthenticatedSigner(*this->privateKey, this->vin, challenge, info, tag);
    if (err != nullptr)
      return err;
    this->ctx = std::move(signer);
  } else if (error err = this->ctx->UpdateSignedSessionInfo(challenge, info, tag)) {
    return err;
  }
  if (!this->ready) {
    this->ready = true;
    this->readySignal.Close();  // Notifies blocked callers that we're ready to authorize commands
  }
  return nullptr;
}

}  // namespace tesla::dispatcher
