// Ports of internal/dispatcher/dispatcher_test.go and pkg/protocol/error_test.go

#include <thread>

#include "internal/authentication/native.h"
#include "internal/dispatcher/dispatcher.h"
#include "pkg/connector/ble/ble.h"
#include "pkg/protocol/domains.h"
#include "pkg/protocol/error.h"
#include "testing.h"
#include "verifier.h"

using namespace tesla;
using namespace tesla::dispatcher;
using connector::AuthMethod;
using go::Context;
using universal::RoutableMessage;

namespace {

constexpr auto testDomain = UniversalMessage_Domain_DOMAIN_INFOTAINMENT;
constexpr auto otherDomain = UniversalMessage_Domain_DOMAIN_VEHICLE_SECURITY;
const auto quiescentDelay = go::milliseconds(std::getenv("SLOW") ? 1500 : 100);  // SLOW=1 for valgrind
const error errTimeout = errors::New("dispatcher: simulated timeout");

const bytes testCommandPayload{0x12, 0x0a, 0xf2, 0x02, 0x07, 0x0a, 0x05, 'h', 'e', 'l', 'l', 'o'};

RoutableMessage testCommand(universal::Domain domain = testDomain) {
  RoutableMessage message;
  universal::SetDomain(&message.has_to_destination, &message.to_destination, domain);
  universal::SetProtobufMessageAsBytes(&message, testCommandPayload);
  return message;
}

struct dummyConnector : connector::Connector {
  using Callback = std::function<std::optional<bytes>(dummyConnector &, RoutableMessage &)>;

  go::Chan<bytes> &Receive() override { return this->outbox; }
  const std::string &VIN() const override { return this->vin; }
  void Close() override {}
  AuthMethod PreferredAuthMethod() const override { return AuthMethod::GCM; }
  go::Duration RetryInterval() const override { return go::milliseconds(1); }
  go::Duration AllowedLatency() const override { return go::seconds(1); }

  authentication::ECDHPrivateKey &domainKey(universal::Domain domain) {
    auto &key = this->keys[domain];
    if (key == nullptr)
      key = authentication::NewECDHPrivateKey().first;
    return *key;
  }

  static std::optional<bytes> handleSessionInfoRequests(dummyConnector &d, RoutableMessage &message) {
    if (message.which_payload != UniversalMessage_RoutableMessage_session_info_request_tag)
      return std::nullopt;
    const auto domain = universal::ToDomain(message);
    auto verifier = authentication::NewVerifier(d.domainKey(domain), AsBytes(d.vin), domain,
                                                proto::GetBytes(message.payload.session_info_request.public_key))
                        .first;
    RoutableMessage reply = initReply(message);
    verifier->SetSessionInfo(proto::GetBytes(message.uuid), &reply);
    return proto::Marshal(reply).first;
  }

  static RoutableMessage initReply(const RoutableMessage &message) {
    RoutableMessage reply;
    universal::SetRoutingAddress(&reply.has_to_destination, &reply.to_destination,
                                 proto::GetBytes(message.from_destination.sub_destination.routing_address));
    universal::SetDomain(&reply.has_from_destination, &reply.from_destination, universal::ToDomain(message));
    proto::SetBytes(reply.request_uuid, proto::GetBytes(message.uuid));
    return reply;
  }

  error Send(const Context &, ByteView buffer) override {
    if (!this->AckRequests)
      return errTimeout;
    if (!this->errorQueue.empty()) {
      error err = this->errorQueue.front();
      this->errorQueue.erase(this->errorQueue.begin());
      return err;
    }
    RoutableMessage message;
    CHECK_OK(proto::Unmarshal(buffer, &message));
    if (!this->dropReplies && this->callback) {
      if (auto response = this->callback(*this, message))
        CHECK(this->outbox.TrySend(std::move(*response)));
    }
    this->inbox.push_back(std::move(message));
    return nullptr;
  }

  void EnqueueReply(const RoutableMessage &message) {
    CHECK(this->outbox.TrySend(std::move(proto::Marshal(message).first)));
  }

  std::string vin{"0123456789ABCDEFG"};
  std::vector<RoutableMessage> inbox;
  Callback callback{handleSessionInfoRequests};
  go::Chan<bytes> outbox{50};
  std::vector<error> errorQueue;
  std::map<universal::Domain, std::shared_ptr<authentication::ECDHPrivateKey>> keys;
  bool dropReplies{false};
  bool AckRequests{true};
};

RoutableMessage replyWithPayload(protocol::Receiver &rsp, const std::string &payload) {
  const receiverKey &key = static_cast<receiver &>(rsp).key;
  RoutableMessage reply;
  universal::SetRoutingAddress(&reply.has_to_destination, &reply.to_destination, key.address);
  universal::SetDomain(&reply.has_from_destination, &reply.from_destination, key.domain);
  proto::SetBytes(reply.request_uuid, key.uuid);
  universal::SetProtobufMessageAsBytes(&reply, AsBytes(payload));
  return reply;
}

Context withTimeout(go::Duration timeout) { return Context::WithTimeout(Context::Background(), timeout); }

struct Setup {
  explicit Setup(bool withKey = true, bool session = true) {
    if (withKey)
      this->key = authentication::NewECDHPrivateKey().first;
    this->dispatcher = New(&this->conn, this->key).first;
    CHECK_OK(this->dispatcher->Start(Context::Background()));
    if (session)
      CHECK_OK(this->dispatcher->StartSession(withTimeout(quiescentDelay), testDomain));
  }
  /// Waits for a response and returns its payload.
  std::optional<std::string> recv(protocol::Receiver &rsp, const Context &ctx) {
    if (go::Select(this->dispatcher.get(), rsp.Recv(), ctx.Done()) == 1)
      return std::nullopt;
    auto message = rsp.Recv().TryRecv();
    const ByteView payload = universal::GetProtobufMessageAsBytes(*message);
    return std::string(payload.begin(), payload.end());
  }
  dummyConnector conn;
  std::shared_ptr<authentication::NativeECDHKey> key;
  std::unique_ptr<Dispatcher> dispatcher;
};

error sendError(const Setup &s, const Context &ctx, AuthMethod auth, universal::Domain domain = testDomain) {
  auto message = testCommand(domain);
  return s.dispatcher->Send(ctx, &message, auth).second;
}

}  // namespace

TEST(SendWithoutSession) {
  Setup s(true, false);
  const auto ctx = withTimeout(go::seconds(1));
  CHECK_IS(sendError(s, ctx, AuthMethod::GCM), protocol::ErrNoSession);
  CHECK_OK(sendError(s, ctx, AuthMethod::None));
  CHECK(sendError(s, ctx, AuthMethod::None, UniversalMessage_Domain_DOMAIN_BROADCAST) != nullptr);
}

TEST(StartSession) {
  Setup s;
  const auto ctx = withTimeout(quiescentDelay);
  auto message = testCommand();
  auto [rsp, err] = s.dispatcher->Send(ctx, &message, AuthMethod::GCM);
  REQUIRE(err == nullptr);
  s.conn.EnqueueReply(replyWithPayload(*rsp, "hello world"));
  CHECK(s.recv(*rsp, ctx) == "hello world");
  // Timeout
  CHECK(!s.recv(*rsp, ctx).has_value());
  CHECK_IS(ctx.Err(), go::DeadlineExceeded);
}

// The reply arrives from another thread, like it does from ESPHome's main loop.
TEST(ReplyFromAnotherThread) {
  Setup s;
  const auto ctx = withTimeout(go::seconds(5));
  auto message = testCommand();
  auto [rsp, err] = s.dispatcher->Send(ctx, &message, AuthMethod::GCM);
  REQUIRE(err == nullptr);
  std::thread car([&, &rsp = rsp] {
    std::this_thread::sleep_for(go::milliseconds(50));
    s.conn.EnqueueReply(replyWithPayload(*rsp, "late"));
  });
  const auto start = go::Now();
  CHECK(s.recv(*rsp, ctx) == "late");
  CHECK(go::Since(start) < go::milliseconds(500));
  car.join();

  const auto cancelable = Context::WithCancel(ctx);
  std::thread canceler([&] {
    std::this_thread::sleep_for(go::milliseconds(50));
    cancelable.Cancel();
  });
  CHECK(!s.recv(*rsp, cancelable).has_value());
  CHECK_IS(cancelable.Err(), go::Canceled);
  CHECK(go::Since(start) < go::milliseconds(1000));
  canceler.join();
}

TEST(InvalidMessages) {
  Setup s;
  const auto ctx = withTimeout(5 * quiescentDelay);
  auto command = testCommand();
  auto [rsp, err] = s.dispatcher->Send(ctx, &command, AuthMethod::GCM);
  REQUIRE(err == nullptr);
  // Dump a bunch of invalid replies in the queue and verify that the dispatcher filters all of them out.
  s.conn.outbox.TrySend(bytes{'I', '\'', 'm', ' ', 'n', 'o', 't', ' ', 'v', 'a', 'l', 'i', 'd'});
  auto bad = [&, &rsp = rsp](void (*change)(RoutableMessage &)) {
    auto reply = replyWithPayload(*rsp, "bad");
    change(reply);
    s.conn.EnqueueReply(reply);
  };
  bad([](auto &m) { proto::SetBytes(m.request_uuid, {}); });
  bad([](auto &m) { proto::SetBytes(m.request_uuid, bytes(15)); });
  bad([](auto &m) { m.request_uuid->bytes[0] ^= 1; });
  bad([](auto &m) { m.to_destination.sub_destination.routing_address->bytes[0] ^= 1; });
  bad([](auto &m) { universal::SetRoutingAddress(&m.has_to_destination, &m.to_destination, bytes(3)); });
  bad([](auto &m) { universal::SetDomain(&m.has_to_destination, &m.to_destination, testDomain); });
  bad([](auto &m) { m.from_destination.sub_destination.domain = otherDomain; });
  bad([](auto &m) { m.has_from_destination = false; });
  bad([](auto &m) {
    m.has_to_destination = false;
    std::free(m.to_destination.sub_destination.routing_address);
    m.to_destination = {};
  });
  // ...and make sure the valid response gets through.
  s.conn.EnqueueReply(replyWithPayload(*rsp, "ack"));
  CHECK(s.recv(*rsp, ctx) == "ack");
  CHECK(!rsp->Recv().TryRecv().has_value());
}

TEST(VehicleDropsReply) {
  Setup s;
  s.conn.dropReplies = true;
  s.dispatcher->sessions.erase(testDomain);
  CHECK_IS(s.dispatcher->StartSession(withTimeout(quiescentDelay), testDomain), go::DeadlineExceeded);
  CHECK(s.conn.inbox.size() > 5);  // it kept asking
}

// Session info that isn't authenticated properly must not start a session.
TEST(UntrustedSessionInfo) {
  for (int variant = 0; variant < 4; variant++) {
    Setup s;
    const auto ctx = withTimeout(quiescentDelay);
    auto command = testCommand(otherDomain);
    auto [rsp, err] = s.dispatcher->Send(ctx, &command, AuthMethod::None);
    REQUIRE(err == nullptr);
    const receiverKey &key = static_cast<receiver &>(*rsp).key;
    auto verifier = authentication::NewVerifier(s.conn.domainKey(otherDomain), AsBytes(s.conn.vin), otherDomain,
                                                s.key->PublicBytes())
                        .first;
    auto reply = replyWithPayload(*rsp, "");
    CHECK_OK(verifier->SetSessionInfo(key.uuid, &reply));
    if (variant < 3)  // even with a prepared session
      s.dispatcher->sessions[otherDomain] = std::make_unique<session>(s.key, s.conn.vin);
    if (variant == 0)
      reply.sub_sigData.signature_data.sig_type.session_info_tag.tag->bytes[0] ^= 1;
    if (variant == 1)
      reply.payload.session_info->bytes[5] ^= 1;
    if (variant == 2)
      universal::ClearSignatureData(&reply);
    s.conn.EnqueueReply(reply);
    CHECK(s.recv(*rsp, ctx).has_value());
    CHECK_IS(sendError(s, ctx, AuthMethod::GCM, otherDomain), protocol::ErrNoSession);
  }
}

TEST(VehicleUnreachable) {
  Setup s;
  s.conn.AckRequests = false;
  CHECK_IS(sendError(s, withTimeout(quiescentDelay), AuthMethod::None), errTimeout);
}

TEST(Connect) {
  Setup s(true, false);
  s.conn.dropReplies = true;
  CHECK_IS(s.dispatcher->StartSessions(withTimeout(quiescentDelay), {}), go::DeadlineExceeded);
  CHECK_IS(sendError(s, withTimeout(quiescentDelay), AuthMethod::GCM), protocol::ErrNoSession);
  s.conn.dropReplies = false;
  CHECK_OK(s.dispatcher->StartSessions(withTimeout(quiescentDelay), {}));
  CHECK_OK(sendError(s, withTimeout(quiescentDelay), AuthMethod::GCM));
  CHECK_OK(sendError(s, withTimeout(quiescentDelay), AuthMethod::GCM, otherDomain));
}

TEST(ClearSessions) {
  Setup s;
  s.dispatcher->ClearSessions();
  CHECK_IS(sendError(s, withTimeout(quiescentDelay), AuthMethod::GCM), protocol::ErrNoSession);
  CHECK_OK(s.dispatcher->StartSession(withTimeout(quiescentDelay), testDomain));
  CHECK_OK(sendError(s, withTimeout(quiescentDelay), AuthMethod::GCM));
}

TEST(RetrySend) {
  Setup s;
  const error errFoo = errors::New("not enough pylons");
  for (int i = 0; i < 3; i++)
    s.conn.errorQueue.push_back(std::make_shared<protocol::CommandError>(errTimeout, false, true));
  s.conn.errorQueue.push_back(std::make_shared<protocol::CommandError>(errFoo, true, true));
  CHECK_IS(sendError(s, withTimeout(go::seconds(1)), AuthMethod::None), errFoo);
  CHECK(s.conn.errorQueue.empty());
  CHECK(s.dispatcher->handlers.empty());
}

TEST(SendTimeout) {
  Setup s;
  for (int i = 0; i < 50; i++)
    s.conn.errorQueue.push_back(std::make_shared<protocol::CommandError>(errTimeout, false, true));
  error err = sendError(s, withTimeout(s.dispatcher->RetryInterval() / 2), AuthMethod::None);
  CHECK_IS(err, go::DeadlineExceeded);
  const auto *e = errors::As<protocol::Error>(err);
  REQUIRE(e != nullptr);
  CHECK(!e->MayHaveSucceeded() && e->Temporary());
}

// An expired context must end the retries, even if the command can never be authorized.
TEST(AuthorizeGivesUp) {
  Setup s;
  s.dispatcher->sessions[testDomain]->ctx->counter = 0xFFFFFFFF;
  CHECK_IS(sendError(s, withTimeout(quiescentDelay), AuthMethod::GCM), go::DeadlineExceeded);
}

TEST(StopDispatcher) {
  Setup s;
  s.dispatcher->Stop();
  CHECK_IS(sendError(s, withTimeout(quiescentDelay), AuthMethod::None), protocol::ErrNotConnected);
  s.conn.outbox.TrySend(bytes{1});
  CHECK(!s.dispatcher->ProcessNext());
}

TEST(DoNotBlockOnResponder) {
  Setup s;
  const auto ctx = withTimeout(quiescentDelay);
  auto message1 = testCommand(), message2 = testCommand();
  auto rsp1 = s.dispatcher->Send(ctx, &message1, AuthMethod::None).first;
  auto rsp2 = s.dispatcher->Send(ctx, &message2, AuthMethod::None).first;
  for (size_t i = 0; i < 2 * receiverBufferSize; i++)
    s.conn.EnqueueReply(replyWithPayload(*rsp1, "mailbox stuffer"));
  s.conn.EnqueueReply(replyWithPayload(*rsp2, "I shouldn't be blocked"));
  CHECK(s.recv(*rsp2, ctx).has_value());
  // Check that receiverBufferSize messages (and no more!) arrived at rsp1
  for (size_t i = 0; i < receiverBufferSize; i++)
    CHECK(s.recv(*rsp1, ctx).has_value());
  CHECK(!rsp1->Recv().TryRecv().has_value());
}

TEST(NoKey) {
  Setup s(false, false);
  const auto ctx = withTimeout(quiescentDelay);
  CHECK_IS(s.dispatcher->RequestSessionInfo(ctx, testDomain).second, protocol::ErrRequiresKey);
  CHECK_IS(s.dispatcher->StartSession(ctx, testDomain), protocol::ErrRequiresKey);
}

TEST(NoValidHandshakeResponse) {
  Setup s(true, false);
  int callbackCount = 0;
  s.conn.callback = [&](dummyConnector &d, RoutableMessage &message) -> std::optional<bytes> {
    auto reply = d.initReply(message);
    universal::SetProtobufMessageAsBytes(&reply, bytes{});
    reply.which_payload = UniversalMessage_RoutableMessage_session_info_tag;
    const std::string tag = "swordfish";
    proto::SetBytes(universal::NewSignatureData(&reply, Signatures_SignatureData_session_info_tag_tag)
                        ->sig_type.session_info_tag.tag,
                    AsBytes(tag));
    if (++callbackCount >= 5) {
      reply.has_signedMessageStatus = true;
      reply.signedMessageStatus.signed_message_fault = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID;
    }
    return proto::Marshal(reply).first;
  };
  CHECK_IS(s.dispatcher->StartSession(withTimeout(go::seconds(5)), testDomain), protocol::ErrKeyNotPaired);
  CHECK(callbackCount == 5);
}

// The car answers with authentic session info that says that the key isn't paired.
TEST(KeyNotOnWhitelist) {
  Setup s(true, false);
  s.conn.callback = [&](dummyConnector &d, RoutableMessage &message) -> std::optional<bytes> {
    const auto domain = universal::ToDomain(message);
    auto verifier =
        authentication::NewVerifier(d.domainKey(domain), AsBytes(d.vin), domain, s.key->PublicBytes()).first;
    auto info = verifier->SessionInfo();
    info.status = Signatures_Session_Info_Status_SESSION_INFO_STATUS_KEY_NOT_ON_WHITELIST;
    const bytes encoded = proto::Marshal(info).first;
    auto reply = d.initReply(message);
    universal::SetProtobufMessageAsBytes(&reply, encoded);
    reply.which_payload = UniversalMessage_RoutableMessage_session_info_tag;
    const bytes tag =
        verifier->session->SessionInfoHMAC(AsBytes(d.vin), proto::GetBytes(message.uuid), encoded).first;
    proto::SetBytes(universal::NewSignatureData(&reply, Signatures_SignatureData_session_info_tag_tag)
                        ->sig_type.session_info_tag.tag,
                    tag);
    return proto::Marshal(reply).first;
  };
  CHECK_IS(s.dispatcher->StartSession(withTimeout(go::seconds(1)), testDomain), protocol::ErrKeyNotPaired);
}

TEST(RetryNonresponsive) {
  Setup s(true, false);
  const auto ctx = Context::WithCancel(Context::Background());
  int callbackCount = 0;
  s.conn.callback = [&](dummyConnector &, RoutableMessage &) -> std::optional<bytes> {
    if (++callbackCount >= 5)
      ctx.Cancel();
    return std::nullopt;
  };
  CHECK_IS(s.dispatcher->StartSession(ctx, testDomain), go::Canceled);
  CHECK(callbackCount == 5);
}

// ---- pkg/protocol/error_test.go ----

TEST(WrappedErrorClassification) {
  const error temporary = errors::Wrap("wrapped", protocol::ErrBusy);
  CHECK(!protocol::MayHaveSucceeded(temporary) && protocol::Temporary(temporary) && protocol::ShouldRetry(temporary));
  const error unknown = errors::Wrap("wrapped", protocol::NewError("command outcome unknown", true, true));
  CHECK(protocol::MayHaveSucceeded(unknown) && protocol::Temporary(unknown) && !protocol::ShouldRetry(unknown));
  CHECK(!protocol::ShouldRetry(nullptr) && !protocol::ShouldRetry(errTimeout));
  const error nominal = std::make_shared<protocol::NominalError>(protocol::ErrBusy);
  CHECK(protocol::IsNominalError(errors::Wrap("x", nominal)) && protocol::ShouldRetry(nominal));
}

TEST(RetriableError) {
  int retriable = 0;
  for (int code = 0; code <= _UniversalMessage_MessageFault_E_MAX; code++) {
    const protocol::RoutableMessageError err{UniversalMessage_MessageFault_E(code)};
    retriable += !err.MayHaveSucceeded() && err.Temporary();
  }
  CHECK(retriable == 8);
  CHECK(protocol::RoutableMessageError{UniversalMessage_MessageFault_E(99)}.String() == "unrecognized error code 99");
}

// ---- pkg/connector/ble ----

namespace {
struct fakeClient : ble::Client {
  error WriteCharacteristic(const Context &, ByteView data) override {
    if (this->writes.size() == this->failAt)
      return errTimeout;
    this->writes.emplace_back(data.begin(), data.end());
    return nullptr;
  }
  void CancelConnection() override { this->closed = true; }
  std::vector<bytes> writes;
  size_t failAt{SIZE_MAX};
  bool closed{false};
};
}  // namespace

TEST(BLESend) {
  fakeClient client;
  ble::Connection conn("VIN", &client);
  bytes message(100);
  for (size_t i = 0; i < message.size(); i++)
    message[i] = i;
  CHECK_OK(conn.Send(Context::Background(), message));
  CHECK(client.writes.size() == 6);  // 102 bytes in blocks of 20
  bytes all;
  for (const auto &write : client.writes)
    all.insert(all.end(), write.begin(), write.end());
  CHECK(all.size() == 102 && all[0] == 0 && all[1] == 100 && Equal(ByteView(all).subspan(2), message));

  client.writes.clear();
  conn.Reset(247);
  CHECK_OK(conn.Send(Context::Background(), message));
  CHECK(client.writes.size() == 1);
  conn.Reset(0);  // unknown MTU
  client.writes.clear();
  client.failAt = 2;
  CHECK_IS(conn.Send(Context::Background(), message), errTimeout);
  conn.Close();
  CHECK(client.closed);
}

TEST(BLEReceive) {
  fakeClient client;
  ble::Connection conn("VIN", &client);
  conn.Reset(247);
  auto next = [&] {
    auto message = conn.Receive().TryRecv();
    return message.has_value() ? Hex(*message) : "none";
  };
  conn.rx(bytes{0, 3, 1});
  CHECK(next() == "none");
  conn.rx(bytes{2, 3, 0, 1, 9, 0});  // the end of one message, a whole one, and the start of a third
  CHECK(next() == "010203" && next() == "09" && next() == "none");
  conn.rx(bytes{2, 7, 8});
  CHECK(next() == "0708");
  conn.rx(bytes{0xFF, 0xFF, 1});  // invalid length
  conn.rx(bytes{0, 1, 5});
  CHECK(next() == "05");
  conn.rx(bytes{0, 2, 1});  // the link drops halfway
  conn.Reset(23);
  conn.rx(bytes{0, 1, 6});
  CHECK(next() == "06" && next() == "none");
  for (uint8_t i = 0; i < 8; i++)
    conn.rx(bytes{0, 1, i});
  for (int i = 0; i < 5; i++)
    CHECK(next() == Hex(bytes{uint8_t(i)}));
  CHECK(next() == "none");
}

TEST(VehicleLocalName) {
  // printf 5YJ30123456789ABC | sha1sum
  CHECK(ble::VehicleLocalName("5YJ30123456789ABC") == "S" "ade9a822faa374f8" "C");
}
