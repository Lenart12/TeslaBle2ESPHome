#include "tesla_ble_capture.h"

#include <algorithm>
#include <cstdio>

#include "car_server.pb.h"
#include "esphome/core/log.h"
#include "pb_decode.h"
#include "signatures.pb.h"
#include "vcsec.pb.h"

namespace esphome::tesla_ble_capture {

ESPHOME_LOG_TAG(TAG, "capture");

static constexpr size_t PART = 150;  // bytes in a line of hex, which fits the log's buffer
static constexpr size_t MAX_QUEUED = 12 * 1024;
static Capture *g_capture = nullptr;

void Capture::setup() { g_capture = this; }

void Capture::add(char kind, const uint8_t *data, size_t size) {
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (this->queued_ + size > MAX_QUEUED) {
    this->lost_++;
    return;
  }
  this->queued_ += size;
  this->replies_.push_back({kind, unsigned(uxTaskGetStackHighWaterMark(nullptr)), {data, data + size}});
}

void Capture::loop() {  // one part at a time, because the log drops lines when it gets too many
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (this->replies_.empty())
    return;
  const Reply &reply = this->replies_.front();
  const size_t size = std::min(PART, reply.data.size() - this->sent_);  // 0 for an empty reply
  char hex[2 * PART + 1] = "";
  for (size_t i = 0; i < size; i++)
    snprintf(hex + 2 * i, 3, "%02x", reply.data[this->sent_ + i]);
  ESP_LOGI(TAG, "%c %u %u %u %u %u %s", reply.kind, this->number_, unsigned(this->sent_), unsigned(reply.data.size()),
           reply.stack_left, this->lost_, hex);
  this->sent_ += size;
  if (this->sent_ < reply.data.size())
    return;
  this->queued_ -= reply.data.size();
  this->replies_.pop_front();
  this->sent_ = 0;
  this->number_++;
}

}  // namespace esphome::tesla_ble_capture

extern "C" bool __real_pb_decode(pb_istream_t *stream, const pb_msgdesc_t *fields, void *message);

/// The linker sends all calls of pb_decode here, so that the library needs no changes.
extern "C" bool __wrap_pb_decode(pb_istream_t *stream, const pb_msgdesc_t *fields, void *message) {
  const char kind = fields == CarServer_Response_fields ? 'I' : fields == VCSEC_FromVCSECMessage_fields ? 'B' : 0;
  if (kind != 0 && esphome::tesla_ble_capture::g_capture != nullptr)
    esphome::tesla_ble_capture::g_capture->add(kind, static_cast<const uint8_t *>(stream->state), stream->bytes_left);
  const bool ok = __real_pb_decode(stream, fields, message);
  // Whether the keys of the car's two computers ever change, for example with a software update
  if (const auto *info = static_cast<const Signatures_SessionInfo *>(message);
      ok && fields == Signatures_SessionInfo_fields && info->publicKey != nullptr && info->publicKey->size == 65) {
    const uint8_t *key = info->publicKey->bytes;
    ESP_LOGI("capture", "Key of the car: %02x%02x%02x%02x%02x%02x", key[1], key[2], key[3], key[4], key[5], key[6]);
  }
  return ok;
}
