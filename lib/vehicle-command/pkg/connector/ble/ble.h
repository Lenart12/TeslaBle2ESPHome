#pragma once
// Port of pkg/connector/ble/ble.go. Scanning, dialing and service discovery belong to the application's BLE stack, which
// implements Client. A Connection outlives the BLE link, and Reset() prepares it for the next one.

#include <atomic>

#include "pkg/connector/connector.h"

namespace tesla::ble {

constexpr int maxBLEMessageSize = 1024;
constexpr int DefaultMTU = 23;

constexpr char vehicleServiceUUID[] = "00000211-b2d1-43f0-9b88-960cebf8b91e";
constexpr char toVehicleUUID[] = "00000212-b2d1-43f0-9b88-960cebf8b91e";
constexpr char fromVehicleUUID[] = "00000213-b2d1-43f0-9b88-960cebf8b91e";

/// The part of go-ble's Client that a Connection uses.
class Client {
 public:
  virtual ~Client() = default;
  /// Writes to toVehicleUUID and waits for the vehicle's confirmation.
  virtual error WriteCharacteristic(const go::Context &ctx, ByteView data) = 0;
  virtual void CancelConnection() = 0;
};

class Connection : public connector::Connector {
 public:
  Connection(std::string vin, Client *client) : vin_(std::move(vin)), client_(client) {}

  connector::AuthMethod PreferredAuthMethod() const override { return connector::AuthMethod::GCM; }
  go::Duration RetryInterval() const override { return go::seconds(1); }
  go::Chan<bytes> &Receive() override { return this->inbox_; }
  void Close() override { this->client_->CancelConnection(); }
  go::Duration AllowedLatency() const override;
  error Send(const go::Context &ctx, ByteView buffer) override;
  const std::string &VIN() const override { return this->vin_; }

  /// Call when the BLE link is up: forgets data of the previous link and takes over the negotiated MTU.
  void Reset(int mtu);
  /// Call with each notification from fromVehicleUUID. Reset and rx have to run on the same thread.
  void rx(ByteView p);

 protected:
  bool flush_();

  std::string vin_;
  Client *client_;
  go::Chan<bytes> inbox_{connector::BufferSize};
  std::atomic<size_t> block_length_{DefaultMTU - 3};
  bytes input_buffer_;
  go::Time last_rx_{};
};

/// The name that the vehicle advertises.
std::string VehicleLocalName(const std::string &vin);

}  // namespace tesla::ble
