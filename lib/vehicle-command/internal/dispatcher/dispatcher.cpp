#include "internal/dispatcher/dispatcher.h"

#include <algorithm>

#include "go/log.h"
#include "pkg/protocol/domains.h"
#include "pkg/protocol/error.h"

namespace tesla::dispatcher {

namespace {
std::string requestID(const universal::RoutableMessage &message) { return Hex(proto::GetBytes(message.request_uuid)); }
}  // namespace

std::pair<std::unique_ptr<Dispatcher>, error> New(connector::Connector *conn,
                                                  std::shared_ptr<authentication::ECDHPrivateKey> privateKey) {
  auto dispatcher = std::make_unique<Dispatcher>();
  dispatcher->conn = conn;
  dispatcher->maxLatency = conn->AllowedLatency();
  dispatcher->privateKey = std::move(privateKey);
  if (error err = authentication::randRead(dispatcher->address.data(), dispatcher->address.size()))
    return {nullptr, err};
  return {std::move(dispatcher), nullptr};
}

void Dispatcher::SetMaxLatency(go::Duration latency) {
  if (latency > go::Duration::zero())
    this->maxLatency = latency;
}

error Dispatcher::StartSession(const go::Context &ctx, universal::Domain domain) {
  auto &s = this->sessions[domain];
  if (s == nullptr) {
    s = std::make_unique<session>(this->privateKey, this->conn->VIN());
  } else if (s->ctx != nullptr) {
    LOG_INFO("Session for %s already started", UniversalMessage_Domain_name(domain));
    return nullptr;
  }
  while (true) {
    auto [retry, err] = this->tryStartSession_(ctx, s.get(), domain);
    if (!retry)
      return err;
  }
}

std::pair<bool, error> Dispatcher::tryStartSession_(const go::Context &ctx, session *s, universal::Domain domain) {
  auto [recv, err] = this->RequestSessionInfo(ctx, domain);
  if (err != nullptr)
    return {false, err};
  // Request sent. A reply is checked before readySignal, because a valid session info can still say that the key isn't
  // paired. (In Go, which one wins is a matter of luck.)
  switch (go::Select(this, ctx.Done(), recv->Recv(), s->readySignal, go::After(this->RetryInterval()))) {
    case 0:
      return {false, ctx.Err()};
    case 1:
      if (auto reply = recv->Recv().TryRecv()) {
        if (error replyErr = protocol::GetError(*reply))
          return {false, replyErr};
      }
      break;
    case 2:
      return {false, nullptr};
    default:
      return {true, nullptr};
  }
  // Reply received. Normally, the dispatcher will close readySignal after processing the reply; the other branches
  // handle malformed vehicle responses.
  switch (go::Select(this, s->readySignal, ctx.Done(), go::After(this->RetryInterval()))) {
    case 0:
      return {false, nullptr};
    case 1:
      return {false, ctx.Err()};
    default:
      return {true, nullptr};
  }
}

error Dispatcher::StartSessions(const go::Context &ctx, const std::vector<universal::Domain> &domains) {
  if (domains.empty())
    return this->StartSessions(ctx, {protocol::DomainVCSEC, protocol::DomainInfotainment});
  for (const universal::Domain domain : domains) {
    if (error err = this->StartSession(ctx, domain))
      return err;
  }
  return nullptr;
}

std::unique_ptr<receiver> Dispatcher::createHandler_(const receiverKey &key, bytes id, ByteView uuid) {
  auto recv = std::make_unique<receiver>(key, this, std::move(id), uuid);
  this->handlers[key] = recv.get();
  return recv;
}

void Dispatcher::checkForSessionUpdate_(const universal::RoutableMessage &message, receiver *handler) {
  const universal::Domain domain = handler->key.domain;
  const ByteView sessionInfo = universal::GetSessionInfo(message);
  if (sessionInfo.data() == nullptr)
    return;

  if (this->privateKey == nullptr) {
    LOG_WARNING("[%s] Discarding session info because client does not have a private key", requestID(message).c_str());
    return;
  }

  if (handler->expired(this->maxLatency)) {
    LOG_WARNING("[%s] Discarding session info because it was received more than %d ms after request",
                requestID(message).c_str(), int(this->maxLatency / go::milliseconds(1)));
    return;
  }

  const Signatures_SignatureData *sigData = universal::GetSignatureData(message);
  if (sigData == nullptr || sigData->which_sig_type != Signatures_SignatureData_session_info_tag_tag ||
      sigData->sig_type.session_info_tag.tag == nullptr) {
    LOG_WARNING("[%s] Discarding unauthenticated session info", requestID(message).c_str());
    return;
  }

  // Not in Go, which only authenticates the UUID that the reply itself carries. A recorded reply would pass.
  if (!Equal(proto::GetBytes(message.request_uuid), handler->uuid)) {
    LOG_WARNING("[%s] Discarding session info for another request", requestID(message).c_str());
    return;
  }

  auto it = this->sessions.find(domain);
  if (it == this->sessions.end()) {
    LOG_ERROR("[%s] Dropping session from unregistered domain %s", requestID(message).c_str(),
              UniversalMessage_Domain_name(domain));
    return;
  }

  if (error err = it->second->processHello(proto::GetBytes(message.request_uuid), sessionInfo,
                                           proto::GetBytes(sigData->sig_type.session_info_tag.tag))) {
    LOG_WARNING("[%s] Session info error: %s", requestID(message).c_str(), err->String().c_str());
    return;
  }
  LOG_INFO("[%s] Updated session info for %s", requestID(message).c_str(), UniversalMessage_Domain_name(domain));
}

error Dispatcher::decrypt_(universal::RoutableMessage *message, receiver *handler) {
  const Signatures_SignatureData *sigData = universal::GetSignatureData(*message);
  if (sigData == nullptr || sigData->which_sig_type != Signatures_SignatureData_AES_GCM_Response_data_tag) {
    // Not in Go: anyone could send a plain "done". Only faults and session info come without encryption,
    // from software 2024.38 on.
    if (handler->encrypted && protocol::GetError(*message) == nullptr &&
        universal::GetSessionInfo(*message).data() == nullptr)
      return protocol::ErrPlaintextResponse;
    return nullptr;
  }
  auto it = this->sessions.find(handler->key.domain);
  if (it == this->sessions.end())
    return protocol::ErrNoDecryptionContext;
  return it->second->decrypt(message, handler);
}

void Dispatcher::process_(universal::RoutableMessage message) {
  receiverKey key;

  if (!message.has_from_destination) {
    LOG_WARNING("[xxx] Dropping message with missing source");
    return;
  }
  key.domain = universal::FromDomain(message);

  const ByteView requestUUID = proto::GetBytes(message.request_uuid);
  if (requestUUID.size() != uuidLength && !requestUUID.empty()) {
    LOG_WARNING("[xxx] Dropping message with invalid request UUID length");
    return;
  }
  if (key.domain != protocol::DomainVCSEC)
    std::copy(requestUUID.begin(), requestUUID.end(), key.uuid.begin());

  if (!message.has_to_destination) {
    LOG_WARNING("[%s] Dropping message with missing destination", requestID(message).c_str());
    return;
  }

  const UniversalMessage_Destination &destination = message.to_destination;
  switch (destination.which_sub_destination) {
    case UniversalMessage_Destination_domain_tag:
      // Deviation from upstream: forward plaintext VCSEC broadcasts when a handler is registered.
      if (destination.sub_destination.domain == UniversalMessage_Domain_DOMAIN_BROADCAST &&
          key.domain == protocol::DomainVCSEC && requestUUID.empty() &&
          universal::GetSignatureData(message) == nullptr &&
          universal::GetSessionInfo(message).data() == nullptr &&
          message.which_payload == UniversalMessage_RoutableMessage_protobuf_message_as_bytes_tag &&
          this->onBroadcast != nullptr) {
        this->onBroadcast(message);
        return;
      }
      LOG_DEBUG("[%s] Dropping message to %s", requestID(message).c_str(),
                UniversalMessage_Domain_name(destination.sub_destination.domain));
      return;
    case UniversalMessage_Destination_routing_address_tag:
      break;
    default:
      LOG_DEBUG("[%s] Dropping message with unrecognized destination type", requestID(message).c_str());
      return;
  }

  const ByteView addr = proto::GetBytes(destination.sub_destination.routing_address);
  if (addr.size() != addressLength) {
    LOG_WARNING("[%s] Dropping message with invalid address length", requestID(message).c_str());
    return;
  }
  std::copy(addr.begin(), addr.end(), key.address.begin());

  auto it = this->handlers.find(key);
  if (it == this->handlers.end()) {
    LOG_WARNING("[%s] Dropping message without registered handler %s", requestID(message).c_str(),
                key.String().c_str());
    return;
  }
  receiver *handler = it->second;

  // Vehicles may proactively include session info if they believe there may have been a desync. This typically
  // accompanies an error message, and so the reply still needs to be passed down to the handler after updating session
  // info.
  this->checkForSessionUpdate_(message, handler);

  // Decryption is a no-op for plaintext messages
  if (error err = this->decrypt_(&message, handler); err == protocol::ErrReplayedResponse) {
    LOG_INFO("[%s] Dropping duplicate vehicle response", requestID(message).c_str());
    return;
  } else if (err != nullptr) {
    LOG_WARNING("[%s] Error decrypting vehicle response: %s", requestID(message).c_str(), err->String().c_str());
    return;
  }

  if (!handler->ch.TrySend(std::move(message)))
    LOG_ERROR("Dropping response to command because response handler queue is full");
}

error Dispatcher::Start(const go::Context &ctx) {
  this->listening = true;
  return nullptr;
}

bool Dispatcher::ProcessNext() {
  if (this->timer != nullptr && go::Now() >= this->timer->WakeAt())
    this->timer->Fire();  // Deviation from upstream.
  if (!this->listening)
    return false;
  const auto messageBytes = this->conn->Receive().TryRecv();
  if (!messageBytes.has_value())
    return false;
  universal::RoutableMessage message;
  if (error err = proto::Unmarshal(*messageBytes, &message)) {
    // Deviation from upstream: forward unwrapped FromVCSECMessage frames if a handler consumes them.
    if (this->onUnwrapped == nullptr || !this->onUnwrapped(*messageBytes))
      LOG_WARNING("Dropping unparseable message: %s", err->String().c_str());
  } else if (!message.has_from_destination && !message.has_to_destination && this->onUnwrapped != nullptr &&
             this->onUnwrapped(*messageBytes)) {
    // Deviation from upstream: consumed as an unwrapped FromVCSECMessage.
  } else {
    this->process_(std::move(message));
  }
  return true;
}

void Dispatcher::Stop() { this->listening = false; }

ReceiverResult Dispatcher::Send(const go::Context &ctx, universal::RoutableMessage *message,
                                connector::AuthMethod auth) {
  if (!this->listening)
    return {nullptr, protocol::ErrNotConnected};
  receiverKey key;
  key.domain = universal::ToDomain(*message);
  if (key.domain == protocol::DomainNone)
    return {nullptr, protocol::NewError("cannot send message without a destination domain", false, false)};

  // Message UUIDs are only used for debugging message logs and are not copied into the receiverKey used to match
  // responses to requests.
  std::array<uint8_t, uuidLength> uuid;
  if (error err = authentication::randRead(uuid.data(), uuid.size()))
    return {nullptr, err};

  if (key.domain == protocol::DomainVCSEC) {
    if (error err = authentication::randRead(key.address.data(), key.address.size()))
      return {nullptr, err};
  } else {
    key.address = this->address;
    key.uuid = uuid;
  }

  proto::SetBytes(message->uuid, uuid);
  universal::SetRoutingAddress(&message->has_from_destination, &message->from_destination, key.address);

  if (auth != connector::AuthMethod::None) {
    auto it = this->sessions.find(key.domain);
    if (it == this->sessions.end() || !it->second->ready) {
      LOG_WARNING("No session available for %s", UniversalMessage_Domain_name(key.domain));
      return {nullptr, protocol::ErrNoSession};
    }
    if (error err = it->second->authorize(ctx, this, message))
      return {nullptr, err};
  }

  auto resp = this->createHandler_(key, authentication::RequestID(*message), uuid);
  resp->encrypted = auth != connector::AuthMethod::None &&
                    (message->flags & 1 << UniversalMessage_Flags_FLAG_ENCRYPT_RESPONSE) != 0;
  auto [encodedMessage, marshalErr] = proto::Marshal(*message);
  if (marshalErr != nullptr)
    return {nullptr, marshalErr};

  while (true) {
    error err = this->conn->Send(ctx, encodedMessage);
    if (err == nullptr)
      return {std::move(resp), nullptr};
    if (!protocol::ShouldRetry(err)) {
      LOG_WARNING("[%s] Terminal transmission error: %s", Hex(uuid).c_str(), err->String().c_str());
      return {nullptr, err};
    }
    LOG_DEBUG("[%s] Retrying transmission after error: %s", Hex(uuid).c_str(), err->String().c_str());
    if (go::Select(this, ctx.Done(), go::After(this->conn->RetryInterval())) == 0)
      return {nullptr, std::make_shared<protocol::CommandError>(ctx.Err(), false, true)};
  }
}

universal::RoutableMessage SessionInfoRequest(universal::Domain domain, ByteView publicBytes) {
  universal::RoutableMessage request;
  universal::SetDomain(&request.has_to_destination, &request.to_destination, domain);
  request.which_payload = UniversalMessage_RoutableMessage_session_info_request_tag;
  proto::SetBytes(request.payload.session_info_request.public_key, publicBytes);
  return request;
}

ReceiverResult Dispatcher::RequestSessionInfo(const go::Context &ctx, universal::Domain domain) {
  LOG_INFO("Requesting session info from %s", UniversalMessage_Domain_name(domain));
  if (this->privateKey == nullptr)
    return {nullptr, protocol::ErrRequiresKey};
  auto request = SessionInfoRequest(domain, this->privateKey->PublicBytes());
  return this->Send(ctx, &request, connector::AuthMethod::None);
}

ByteView Dispatcher::RemotePublicKey(universal::Domain domain) const {
  const auto it = this->sessions.find(domain);
  return it == this->sessions.end() || it->second->ctx == nullptr ? ByteView{} : it->second->ctx->RemotePublicKeyBytes();
}

}  // namespace tesla::dispatcher
