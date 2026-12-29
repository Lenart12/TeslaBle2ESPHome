#pragma once
// Port of internal/dispatcher/dispatcher.go. Cache and LoadCache are not ported, because there is no session cache.
// Tesla runs a listener goroutine. Here the thread that waits for a response handles incoming messages meanwhile (see
// go::Pump), which saves a task's stack per car. All methods have to be called from that one thread.
// Deviations from upstream: SetBroadcastHandler() forwards plaintext VCSEC -> DOMAIN_BROADCAST messages instead of
// dropping them. SetUnwrappedHandler() forwards unwrapped FromVCSECMessage frames instead of dropping them.
// SetTimer() does work on time while a caller waits for a response.

#include <functional>
#include <map>

#include "internal/dispatcher/session.h"
#include "pkg/connector/connector.h"

namespace tesla::dispatcher {

using ReceiverResult = std::pair<std::unique_ptr<protocol::Receiver>, error>;
// Deviation from upstream: callback for plaintext VCSEC broadcasts.
using BroadcastHandler = std::function<void(const universal::RoutableMessage &)>;
// Deviation from upstream: callback for unwrapped FromVCSECMessage frames (no RoutableMessage envelope).
// Returns true if the frame was recognized and handled.
using UnwrappedHandler = std::function<bool(ByteView)>;

/// Handles the RoutableMessage protocol layer for a Vehicle. (Go declares this interface in pkg/vehicle/vehicle.go.)
class sender : public go::Pump {
 public:
  /// Causes the sender to handle messages from the vehicle.
  virtual error Start(const go::Context &ctx) = 0;
  virtual void Stop() = 0;
  /// Transmits message to the vehicle using the provided auth. The client must call StartSessions before calling with
  /// auth set to anything but None.
  virtual ReceiverResult Send(const go::Context &ctx, universal::RoutableMessage *message,
                              connector::AuthMethod auth) = 0;
  /// Performs handshakes with the vehicle security controller and infotainment to allow subsequent commands to be
  /// authenticated.
  virtual error StartSessions(const go::Context &ctx, const std::vector<universal::Domain> &domains) = 0;
  /// Forgets all sessions, so that the next StartSessions performs new handshakes. (Not in Go.)
  virtual void ClearSessions() = 0;
  /// Returns the public key that the vehicle uses for a domain, or nil without a session. (Not in Go.)
  virtual ByteView RemotePublicKey(universal::Domain domain) const = 0;
  /// Returns the recommended retransmission interval for the Connector.
  virtual go::Duration RetryInterval() const = 0;
  /// Sets the maximum allowed clock error.
  virtual void SetMaxLatency(go::Duration latency) = 0;
  /// Called for plaintext VCSEC broadcasts addressed to DOMAIN_BROADCAST. (Deviation from upstream.)
  virtual void SetBroadcastHandler(BroadcastHandler) {}
  /// Called for unwrapped FromVCSECMessage frames without a RoutableMessage envelope. (Deviation from upstream.)
  virtual void SetUnwrappedHandler(UnwrappedHandler) {}
  /// Fires the timer from whichever call is waiting. It has to outlive those calls. (Deviation from upstream.)
  virtual void SetTimer(go::Timer *) {}
};

/// Dispatcher objects send (encrypted) messages to a vehicle and route incoming messages to the appropriate receiver
/// object.
class Dispatcher : public sender {
 public:
  void SetMaxLatency(go::Duration latency) override;
  /// Fetches the transport-layer dependent recommended delay between retry attempts.
  go::Duration RetryInterval() const override { return this->conn->RetryInterval(); }
  /// Sends a blocking request to start an authenticated session with a Domain.
  error StartSession(const go::Context &ctx, universal::Domain domain);
  /// Starts sessions with the provided vehicle domains (or all supported domains, if domains is empty). Unlike Tesla's
  /// version, it starts them one after another.
  error StartSessions(const go::Context &ctx, const std::vector<universal::Domain> &domains) override;
  /// Allows sending and receiving.
  error Start(const go::Context &ctx) override;
  void Stop() override;
  /// Sends a message to a vehicle.
  ReceiverResult Send(const go::Context &ctx, universal::RoutableMessage *message,
                      connector::AuthMethod auth) override;
  /// Sends a handshake request and returns a Receiver for receiving the response.
  ReceiverResult RequestSessionInfo(const go::Context &ctx, universal::Domain domain);
  void ClearSessions() override { this->sessions.clear(); }
  ByteView RemotePublicKey(universal::Domain domain) const override;
  // Deviations from upstream.
  void SetBroadcastHandler(BroadcastHandler handler) override { this->onBroadcast = std::move(handler); }
  void SetUnwrappedHandler(UnwrappedHandler handler) override { this->onUnwrapped = std::move(handler); }
  void SetTimer(go::Timer *value) override { this->timer = value; }

  // go::Pump
  bool ProcessNext() override;
  bool Pending() const override { return this->listening && this->conn->Receive().HasItems(); }
  go::Time WakeAt() const override { return this->timer != nullptr ? this->timer->WakeAt() : go::Time::max(); }

  void closeHandler(receiver *recv) { this->handlers.erase(recv->key); }

  connector::Connector *conn{nullptr};
  std::shared_ptr<authentication::ECDHPrivateKey> privateKey;
  std::array<uint8_t, addressLength> address{};
  go::Duration maxLatency{};
  bool listening{false};
  std::map<universal::Domain, std::unique_ptr<session>> sessions;
  std::map<receiverKey, receiver *> handlers;
  BroadcastHandler onBroadcast;  // Deviation from upstream.
  UnwrappedHandler onUnwrapped;  // Deviation from upstream.
  go::Timer *timer{nullptr};     // Deviation from upstream.

 protected:
  /// Returns true if the caller should retry.
  std::pair<bool, error> tryStartSession_(const go::Context &ctx, session *s, universal::Domain domain);
  std::unique_ptr<receiver> createHandler_(const receiverKey &key, bytes id, ByteView uuid);
  void checkForSessionUpdate_(const universal::RoutableMessage &message, receiver *handler);
  error decrypt_(universal::RoutableMessage *message, receiver *handler);
  void process_(universal::RoutableMessage message);
};

/// Creates a Dispatcher from a Connector. Without a private key, it can only send unauthenticated messages.
std::pair<std::unique_ptr<Dispatcher>, error> New(connector::Connector *conn,
                                                  std::shared_ptr<authentication::ECDHPrivateKey> privateKey);

/// Returns a RoutableMessage that initiates a handshake with a vehicle Domain.
universal::RoutableMessage SessionInfoRequest(universal::Domain domain, ByteView publicBytes);

}  // namespace tesla::dispatcher
