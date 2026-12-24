#pragma once
// Port of pkg/connector/connector.go. The Fleet API connector and its AuthMethod, HMAC, are not ported.

#include "go/go.h"

namespace tesla::connector {

/// Enumerates the different mechanisms vehicles use to authenticate clients.
enum class AuthMethod {
  None,  // Unauthenticated. Typically used for handshake messages.
  GCM,   // Authenticated and encrypted with AES-GCM-ECDH.
};

/// The number of inbound messages that can be queued.
constexpr size_t BufferSize = 5;

/// Sends and receives raw datagrams from a vehicle.
class Connector {
 public:
  virtual ~Connector() = default;
  /// Returns a channel used to receive datagrams sent by the vehicle.
  virtual go::Chan<bytes> &Receive() = 0;
  /// Sends a buffer to the vehicle.
  /// Depending on the error, the vehicle may have received and even acted on the message. For some errors, such as
  /// network timeouts, the client will not be able to determine if this is the case. If the returned error is a
  /// protocol::Error, then the client may be able to determine if the message was received.
  virtual error Send(const go::Context &ctx, ByteView buffer) = 0;
  /// Returns the vehicle identification number of the connected vehicle.
  virtual const std::string &VIN() const = 0;
  /// Terminates the connection to a vehicle. Repeated calls are harmless.
  virtual void Close() = 0;
  /// Returns the AuthMethod that a Dispatcher should use with this connection.
  virtual AuthMethod PreferredAuthMethod() const = 0;
  /// Returns the recommended wait time between transmission attempts.
  virtual go::Duration RetryInterval() const = 0;
  /// Returns the maximum permitted delay between sending a request and receiving a response with an updated vehicle
  /// clock.
  virtual go::Duration AllowedLatency() const = 0;
};

}  // namespace tesla::connector
