#pragma once
// Helpers around lib/car_worker/passive_auth.proto (nanopb-generated passive_auth.pb.{h,c}) for VCSEC passive entry.

#include <array>
#include <cstdint>
#include <string>

#include <psa/crypto.h>

#include "go/go.h"
#include "go/proto.h"
#include "passive_auth.pb.h"

namespace esphome::tesla_ble::passive_auth {

using ::tesla::ByteView;
using ::tesla::bytes;
using ::tesla::error;
namespace errors = ::tesla::errors;
namespace proto = ::tesla::proto;

constexpr size_t kKeyIdLength = 4;
constexpr size_t kTagLength = 16;
constexpr size_t kTokenLength = 20;
constexpr uint32_t kFaultIvSmallerThanExpected = 3;

/// Returns the 4-byte VCSEC key identifier: SHA-1(public_key)[:4].
inline std::pair<bytes, error> compute_key_id(ByteView public_key) {
  bytes digest(PSA_HASH_LENGTH(PSA_ALG_SHA_1));
  size_t length = 0;
  const psa_status_t status = psa_hash_compute(PSA_ALG_SHA_1, public_key.data(), public_key.size(), digest.data(),
                                               digest.size(), &length);
  if (status != PSA_SUCCESS || length < kKeyIdLength)
    return {bytes{}, errors::New("SHA-1 failed: PSA error " + std::to_string(status))};
  digest.resize(kKeyIdLength);
  return {std::move(digest), nullptr};
}

/// Encrypts a legacy VCSEC SignedMessage using AES-128-GCM with a 4-byte big-endian counter IV.
inline std::pair<bytes, error> encode_signed_auth_response(
    psa_key_id_t gcm_key, ByteView key_id, uint32_t counter, PassiveAuth_AuthenticationLevel level,
    PassiveAuth_AuthenticationRejection rejection, PassiveAuth_SignatureType sig_type, ByteView token_aad) {
  proto::Message<PassiveAuth_UnsignedMessage> unsigned_msg;
  unsigned_msg.which_sub_message = PassiveAuth_UnsignedMessage_authenticationResponse_tag;
  auto &resp = unsigned_msg.sub_message.authenticationResponse;
  resp.authenticationLevel = level;
  resp.authenticationRejection = rejection;
  auto [plaintext, marshal_err] = proto::Marshal(unsigned_msg);
  if (marshal_err != nullptr)
    return {bytes{}, marshal_err};

  const std::array<uint8_t, 4> iv = {
      uint8_t((counter >> 24) & 0xFF),
      uint8_t((counter >> 16) & 0xFF),
      uint8_t((counter >> 8) & 0xFF),
      uint8_t(counter & 0xFF),
  };
  const size_t pt_len = plaintext.size();
  bytes sealed(pt_len + kTagLength);
  size_t written = 0;
  // Pass non-null pointers even for empty plaintext/AAD for ESP32 hardware AES-GCM driver compatibility.
  const uint8_t *in_ptr = pt_len != 0 ? plaintext.data() : iv.data();
  const uint8_t *aad_ptr = !token_aad.empty() ? token_aad.data() : iv.data();
  const psa_status_t status = psa_aead_encrypt(gcm_key, PSA_ALG_GCM, iv.data(), iv.size(), aad_ptr, token_aad.size(),
                                               in_ptr, pt_len, sealed.data(), sealed.size(), &written);
  if (status != PSA_SUCCESS || written != pt_len + kTagLength)
    return {bytes{}, errors::New("legacy AES-GCM failed: PSA error " + std::to_string(status))};

  proto::Message<PassiveAuth_ToVCSECMessage> env;
  env.has_signedMessage = true;
  auto &sm = env.signedMessage;
  proto::SetBytes(sm.protobufMessageAsBytes, ByteView(sealed.data(), pt_len));
  sm.signatureType = sig_type;
  proto::SetBytes(sm.signature, ByteView(sealed.data() + pt_len, kTagLength));
  proto::SetBytes(sm.keyId, key_id);
  sm.counter = counter;
  return proto::Marshal(env);
}

/// Encodes VCSEC.UnsignedMessage { InformationRequest { GET_SESSION_DATA (4), keyId } }.
inline bytes encode_get_session_data_request(ByteView key_id) {
  proto::Message<PassiveAuth_UnsignedMessage> msg;
  msg.which_sub_message = PassiveAuth_UnsignedMessage_InformationRequest_tag;
  auto &req = msg.sub_message.InformationRequest;
  req.informationRequestType = PassiveAuth_InformationRequestType_INFORMATION_REQUEST_TYPE_GET_SESSION_DATA;
  req.which_key = PassiveAuth_InformationRequest_keyId_tag;
  proto::SetBytes(req.key.keyId.publicKeySHA1, key_id);
  return proto::Marshal(msg).first;
}

}  // namespace esphome::tesla_ble::passive_auth
