#pragma once
// Port of internal/authentication/peer.go, without the parts for HMAC and detached signing (see signer.h).

#include <array>

#include "internal/authentication/metadata.h"

namespace tesla::authentication {

struct sessionInfo {
  uint32_t counter;
  uint32_t expiresAt;
};

/// A Peer is the parent type for Signer and Verifier.
class Peer {
 public:
  uint32_t timestamp() const { return uint32_t(go::Since(this->timeZero) / go::seconds(1)); }
  /// Populates metadata.
  error extractMetadata(metadata *meta, const universal::RoutableMessage &message, const sessionInfo &info,
                        Signatures_SignatureType method) const;
  std::pair<bytes, error> responseMetadata(const universal::RoutableMessage &message, ByteView id,
                                           uint32_t counter) const;

  universal::Domain domain{UniversalMessage_Domain_DOMAIN_BROADCAST};
  bytes verifierName;
  uint32_t counter{0};
  std::array<uint8_t, epochIDLength> epoch{};
  go::Time timeZero{};
  std::shared_ptr<Session> session;
};

/// Identifies a request, so that the response can be tied to it. Empty (nil) for unsigned messages.
bytes RequestID(const universal::RoutableMessage &message);

}  // namespace tesla::authentication
