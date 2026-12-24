#include "pkg/connector/ble/ble.h"

#include <algorithm>

#include <psa/crypto.h>

#include "go/log.h"

namespace tesla::ble {

namespace {
constexpr go::Duration rxTimeout = go::seconds(1);   // Timeout interval between receiving chunks of a message
constexpr go::Duration maxLatency = go::seconds(4);  // Max allowed error when syncing vehicle clock
}  // namespace

go::Duration Connection::AllowedLatency() const { return maxLatency; }

bool Connection::flush_() {
  if (this->input_buffer_.size() < 2)
    return false;
  const size_t msgLength = 256 * this->input_buffer_[0] + this->input_buffer_[1];
  if (msgLength > maxBLEMessageSize) {
    LOG_WARNING("Dropping BLE message with invalid length %u", unsigned(msgLength));
    this->input_buffer_.clear();
    return false;
  }
  if (this->input_buffer_.size() < 2 + msgLength)
    return false;
  const auto begin = this->input_buffer_.begin() + 2;
  bytes buffer(begin, begin + msgLength);
  LOG_DEBUG("RX: %s", Hex(buffer).c_str());
  this->input_buffer_.erase(this->input_buffer_.begin(), begin + msgLength);
  if (!this->inbox_.TrySend(std::move(buffer))) {
    LOG_WARNING("Dropping BLE message because the inbox is full");
    return false;
  }
  return true;
}

void Connection::rx(ByteView p) {
  if (go::Since(this->last_rx_) > rxTimeout)
    this->input_buffer_.clear();
  this->last_rx_ = go::Now();
  this->input_buffer_.insert(this->input_buffer_.end(), p.begin(), p.end());
  while (this->flush_()) {
  }
}

void Connection::Reset(int mtu) {
  this->input_buffer_.clear();
  this->inbox_.Clear();
  this->block_length_ = std::clamp(mtu, DefaultMTU, maxBLEMessageSize) - 3;  // 3 bytes for header
}

error Connection::Send(const go::Context &ctx, ByteView buffer) {
  LOG_DEBUG("TX: %s", Hex(buffer).c_str());
  bytes out{uint8_t(buffer.size() >> 8), uint8_t(buffer.size())};
  out.insert(out.end(), buffer.begin(), buffer.end());
  const size_t blockLength = this->block_length_;
  for (size_t sent = 0; sent < out.size(); sent += blockLength) {
    if (error err = this->client_->WriteCharacteristic(
            ctx, ByteView(out).subspan(sent, std::min(blockLength, out.size() - sent))))
      return err;
  }
  return nullptr;
}

std::string VehicleLocalName(const std::string &vin) {
  psa_crypto_init();
  uint8_t digest[PSA_HASH_LENGTH(PSA_ALG_SHA_1)];
  size_t length;
  if (psa_hash_compute(PSA_ALG_SHA_1, AsBytes(vin).data(), vin.size(), digest, sizeof(digest), &length) != PSA_SUCCESS)
    return "";
  return "S" + Hex(ByteView(digest).first(8)) + "C";
}

}  // namespace tesla::ble
