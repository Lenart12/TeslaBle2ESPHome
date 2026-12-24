#pragma once
// Port of pkg/protocol/domains.go

#include "pkg/protocol/protobuf/messages.h"

namespace tesla::protocol {

/// Identifies the vehicle subsystem to route a command to. Each Domain manages its own key pair.
using Domain = universal::Domain;

constexpr Domain DomainNone = UniversalMessage_Domain_DOMAIN_BROADCAST;
/// Handles (un)lock, remote start drive, keychain management commands.
constexpr Domain DomainVCSEC = UniversalMessage_Domain_DOMAIN_VEHICLE_SECURITY;
/// Handles commands that terminate on the vehicle's infotainment system.
constexpr Domain DomainInfotainment = UniversalMessage_Domain_DOMAIN_INFOTAINMENT;

}  // namespace tesla::protocol
