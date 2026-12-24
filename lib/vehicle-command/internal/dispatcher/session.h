#pragma once
// Port of internal/dispatcher/session.go. Tesla's locks are gone, because one thread does everything for a vehicle.
// authorize has no AuthMethod parameter, because AES-GCM is the only one left.

#include "internal/authentication/signer.h"
#include "internal/dispatcher/receiver.h"

namespace tesla::dispatcher {

/// Can authorize commands going to the vehicle and authenticate session info arriving from the vehicle.
class session {
 public:
  session(std::shared_ptr<authentication::ECDHPrivateKey> privateKey, const std::string &vin)
      : vin(vin.begin(), vin.end()), privateKey(std::move(privateKey)) {}

  error decrypt(universal::RoutableMessage *message, receiver *handler);
  error authorize(const go::Context &ctx, go::Pump *pump, universal::RoutableMessage *command);
  /// Verifies a session info message from the vehicle. The caller must verify that the challenge matches the UUID of a
  /// recently-transmitted message.
  error processHello(ByteView challenge, ByteView info, ByteView tag);

  std::unique_ptr<authentication::Signer> ctx;
  bytes vin;
  std::shared_ptr<authentication::ECDHPrivateKey> privateKey;
  bool ready{false};
  go::Chan<go::Empty> readySignal{1};  // closed once ready
};

}  // namespace tesla::dispatcher
