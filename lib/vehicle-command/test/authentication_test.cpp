// Ports of internal/authentication/*_test.go

#include <algorithm>

#include "internal/authentication/native.h"
#include "internal/authentication/window.h"
#include "testing.h"
#include "verifier.h"

using namespace tesla;
using namespace tesla::authentication;

namespace {

constexpr auto testVerifierDomain = UniversalMessage_Domain_DOMAIN_VEHICLE_SECURITY;
constexpr auto infotainment = UniversalMessage_Domain_DOMAIN_INFOTAINMENT;
const bytes testMessagePlaintext{'h', 'e', 'l', 'l', 'o', ' ', 'w', 'o', 'r', 'l', 'd'};

bytes unhex(const std::string &hex) {
  bytes out;
  for (size_t i = 0; i + 1 < hex.size(); i += 2)
    out.push_back(std::stoi(hex.substr(i, 2), nullptr, 16));
  return out;
}

struct Pair {
  std::shared_ptr<NativeECDHKey> verifierKey, signerKey;
  std::unique_ptr<Verifier> verifier;
  std::unique_ptr<Signer> signer;
};

Pair getVerifierAndSigner() {
  Pair p;
  p.verifierKey = UnmarshalECDHPrivateKey(unhex("72e9a493ba41e792b104274331105fa6c908c27f15913eecc2f4ec115b281ae0"));
  p.signerKey = UnmarshalECDHPrivateKey(unhex("4807e29d46425d07df48193249a6241d411ac4007375c75d5d4a22ecf189cdde"));
  const bytes challenge{0, 1, 2, 3, 4, 5, 6, 7};
  const std::string name = "test_verifier";
  p.verifier = NewVerifier(*p.verifierKey, AsBytes(name), testVerifierDomain, p.signerKey->PublicBytes()).first;
  SignedInfo info = p.verifier->SignedSessionInfo(challenge);
  auto [signer, err] = NewAuthenticatedSigner(*p.signerKey, AsBytes(name), challenge, info.encodedInfo, info.tag);
  CHECK_OK(err);
  p.signer = std::move(signer);
  return p;
}

universal::RoutableMessage messageTo(universal::Domain domain, ByteView payload) {
  universal::RoutableMessage message;
  universal::SetDomain(&message.has_to_destination, &message.to_destination, domain);
  universal::SetProtobufMessageAsBytes(&message, payload);
  return message;
}
universal::RoutableMessage getTestMessage() { return messageTo(testVerifierDomain, testMessagePlaintext); }

int codeOf(const error &err) {
  if (const auto *e = errors::As<ProtocolError>(err))
    return e->Code;
  if (const auto *e = errors::As<InvalidSignatureError>(err))
    return e->Code;
  return err == nullptr ? 0 : -1;
}
void checkCode(const error &err, int expected, int line) {
  if (codeOf(err) != expected)
    testing::Fail(__FILE__, line, "expected code " + std::to_string(expected) + ", got " + testing::Describe(err));
}
#define CHECK_CODE(err, code) checkCode(err, code, __LINE__)

void runVerifyTest(Verifier &verifier, const universal::RoutableMessage &message, int expected, bool expectSessionInfo,
                   int line) {
  auto [plaintext, err] = verifier.Verify(message);
  checkCode(err, expected, line);
  if (expected == errCodeOk ? !Equal(plaintext, testMessagePlaintext) : !plaintext.empty())
    testing::Fail(__FILE__, line, "wrong plaintext " + Hex(plaintext));
  if ((errors::As<InvalidSignatureError>(err) != nullptr) != expectSessionInfo)
    testing::Fail(__FILE__, line, "session info is not as expected");
}
#define VERIFY(verifier, message, code, info) runVerifyTest(verifier, message, code, info, __LINE__)

auto &gcmOf(universal::RoutableMessage &m) {
  return m.sub_sigData.signature_data.sig_type.AES_GCM_Personalized_data;
}

}  // namespace

// ---- window_test.go ----

TEST(SlidingWindow) {
  constexpr uint64_t w = 1 << 0 | 1 << 5;
  const struct {
    uint32_t counter;
    uint64_t window;
    uint32_t newCounter, updatedCounter;
    uint64_t updatedWindow;
    bool ok;
  } tests[] = {
      {100, w, 101, 101, 1 | 1 << 1 | 1 << 6, true},
      {100, w, 103, 103, 1 << 2 | 1 << 3 | 1 << 8, true},
      {100, w, 500, 500, 0, true},
      {100, w, 98, 100, 1 << 0 | 1 << 1 | 1 << 5, true},
      {100, w, 99, 100, w, false},
      {100, w, 3, 100, w, false},
      {100, w, 100, 100, w, false},
      // The edges of Go's shift semantics
      {100, w, 163, 163, 1ull << 63 | 1ull << 62, true},
      {100, w, 164, 164, 1ull << 63, true},
      {100, w, 165, 165, 0, true},
  };
  for (const auto &t : tests) {
    const WindowUpdate u = updateSlidingWindow(t.counter, t.window, t.newCounter);
    CHECK(u.counter == t.updatedCounter && u.window == t.updatedWindow && u.ok == t.ok);
  }
  SlidingWindow s;
  CHECK(s.Update(7) && !s.Update(7) && s.Update(6) && !s.Update(6) && s.Update(9) && s.Update(8) && !s.Update(7));
}

// ---- metadata_test.go, error_test.go, protocol_doc_test.go ----

TEST(OutOfOrder) {
  metadata meta;
  const std::string hello = "hello", world = "world";
  CHECK_OK(meta.Add(Signatures_Tag_TAG_DOMAIN, AsBytes(hello)));
  CHECK_OK(meta.Add(Signatures_Tag_TAG_PERSONALIZATION, AsBytes(world)));
  CHECK_IS(meta.Add(Signatures_Tag_TAG_DOMAIN, AsBytes(world)), errOutOfOrderMetadata);
}

TEST(ValueTooLong) {
  metadata meta;
  CHECK_IS(meta.Add(Signatures_Tag_TAG_DOMAIN, bytes(256)), ErrMetadataFieldTooLong);
}

TEST(CheckSum) {
  metadata meta;
  const std::string vin = "testVIN";
  meta.AddByte(Signatures_Tag_TAG_SIGNATURE_TYPE, 5);
  meta.AddByte(Signatures_Tag_TAG_DOMAIN, 2);
  meta.Add(Signatures_Tag_TAG_PERSONALIZATION, AsBytes(vin));
  meta.Add(Signatures_Tag_TAG_EPOCH, unhex("aada928a4f215f55f9e6e45e66b6521e"));
  meta.AddUint32(Signatures_Tag_TAG_EXPIRES_AT, 0x0e74);
  meta.AddUint32(Signatures_Tag_TAG_COUNTER, 0x053a);
  CHECK(Hex(meta.Checksum({})) == "abab04d804499813382efd74a06791ce2de777439603246dfbaa8392ca05868e");
}

TEST(ErrCodeString) {
  CHECK(newError(UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_KEYCHAIN_IS_FULL, "foobar")->String() ==
        "KeychainIsFull: foobar");
}

// The worked example in pkg/protocol/protocol.md.
TEST(ProtocolDocAESGCMExample) {
  const std::string vin = "5YJ30123456789ABC";
  metadata meta;
  meta.AddByte(Signatures_Tag_TAG_SIGNATURE_TYPE, Signatures_SignatureType_SIGNATURE_TYPE_AES_GCM_PERSONALIZED);
  meta.AddByte(Signatures_Tag_TAG_DOMAIN, infotainment);
  meta.Add(Signatures_Tag_TAG_PERSONALIZATION, AsBytes(vin));
  meta.Add(Signatures_Tag_TAG_EPOCH, unhex("4c463f9cc0d3d26906e982ed224adde6"));
  meta.AddUint32(Signatures_Tag_TAG_EXPIRES_AT, 2655);
  meta.AddUint32(Signatures_Tag_TAG_COUNTER, 7);
  meta.AddUint32(Signatures_Tag_TAG_FLAGS, 1 << UniversalMessage_Flags_FLAG_ENCRYPT_RESPONSE);
  const bytes aad = meta.Checksum({});
  auto sha = newSHA256();
  sha->Write(unhex("000105010103021135594a333031323334353637383941424303104c463f9cc0d3d26906e982ed224adde604040000"
                   "0a5f050400000007070400000002ff"));
  CHECK(Equal(aad, sha->Sum()));

  // The documented key, from its private key and the car's public key
  auto key = UnmarshalECDHPrivateKey(unhex("2538cdc29a97c19c1e99a637d6cf4f8c970c118b56ede1e6323e6d162c4b30db"));
  REQUIRE(key != nullptr);
  auto [session, err] = key->Exchange(unhex("04c7a1f47138486aa4729971494878d33b1a24e39571f748a6e16c5955b3d877d3a6aaa0e955166474af5d32c410f4"
                                          "39a2234137ad1bb085fd4e8813c958f11d97"));
  REQUIRE(err == nullptr);
  CHECK(Hex(static_cast<NativeSession &>(*session).key) == "1b2fce19967b79db696f909cff89ea9a");
  auto [plaintext, decryptErr] = session->Decrypt(unhex("dbf79447fa156674dae1caed"), unhex("38038e8c0f2e"), aad,
                                                  unhex("c228e0ff64991481db3a7bbc133696c5"));
  CHECK_OK(decryptErr);
  CHECK(Hex(plaintext) == "120452020801");
}

// ---- ecdh_test.go ----

TEST(SharedKey) {
  // Test values are chosen so that the shared secret has a leading 0x00 byte
  auto vehicleKey = UnmarshalECDHPrivateKey(unhex("5260f8d6113875d86f8ee8fea340df1ffb40c658b5455e8c33d797c53a41afd3"));
  REQUIRE(vehicleKey != nullptr);
  bytes phone = unhex("0407fb60b65b94e0de4a954c53be10003d9e69918dedfda5f4e9efb9ebd8c5bd672a53991c4068865d5fb44f97f6cecf"
                      "8398f261dd1d7bc69be676afdc8ffacbcc");
  auto [session, err] = vehicleKey->Exchange(phone);
  REQUIRE(err == nullptr);
  CHECK(Hex(static_cast<NativeSession &>(*session).key) == "0db468f9045e01c1798c54e52d7f408f");
  phone[1] ^= 1;
  CHECK_IS(vehicleKey->Exchange(phone).second, ErrInvalidPublicKey);
  bytes zero(65);
  CHECK_IS(vehicleKey->Exchange(zero).second, ErrInvalidPublicKey);
  zero[0] = 4;
  CHECK_IS(vehicleKey->Exchange(zero).second, ErrInvalidPublicKey);
  CHECK_IS(vehicleKey->Exchange({}).second, ErrInvalidPublicKey);
}

TEST(PrivateKeys) {
  CHECK(UnmarshalECDHPrivateKey(bytes(32)) == nullptr);         // Go rejects zero later, in Exchange
  CHECK(UnmarshalECDHPrivateKey(bytes(32, 0xFF)) == nullptr);   // larger than the curve's order
  CHECK(UnmarshalECDHPrivateKey(bytes(31, 0x01)) == nullptr);
  auto [key, err] = NewECDHPrivateKey();
  REQUIRE(err == nullptr);
  auto copy = UnmarshalECDHPrivateKey(key->PrivateBytes());
  REQUIRE(copy != nullptr);
  CHECK(Equal(copy->PublicBytes(), key->PublicBytes()));
  CHECK(key->PublicBytes()[0] == 4);
}

// ---- peer_test.go ----

TEST(RequestID) {
  bytes tag(19);
  for (size_t i = 0; i < tag.size(); i++)
    tag[i] = i;
  universal::RoutableMessage message;
  CHECK(RequestID(message).empty());
  universal::SetDomain(&message.has_to_destination, &message.to_destination, testVerifierDomain);
  proto::SetBytes(universal::NewSignatureData(&message, Signatures_SignatureData_AES_GCM_Personalized_data_tag)
                      ->sig_type.AES_GCM_Personalized_data.tag,
                  tag);
  const bytes id = RequestID(message);
  CHECK(id[0] == Signatures_SignatureType_SIGNATURE_TYPE_AES_GCM_PERSONALIZED && Equal(ByteView(id).subspan(1), tag));
}

// ---- signer_test.go ----

TEST(SessionInfoUpdates) {
  auto p = getVerifierAndSigner();
  bytes challenge{0, 1, 2, 3, 4, 5, 6, 7};
  const SignedInfo good = p.verifier->SignedSessionInfo(challenge);
  auto update = [&](ByteView info, ByteView tag) { return p.signer->UpdateSignedSessionInfo(challenge, info, tag); };
  CHECK_OK(update(good.encodedInfo, good.tag));

  bytes tag = good.tag;
  tag[0] ^= 1;
  CHECK_CODE(update(good.encodedInfo, tag), errCodeInvalidSignature);
  CHECK_CODE(update(good.encodedInfo, {}), errCodeInvalidSignature);

  challenge[0] ^= 1;
  CHECK_CODE(update(good.encodedInfo, good.tag), errCodeInvalidSignature);
  challenge[0] ^= 1;

  signatures::SessionInfo info;
  CHECK_OK(proto::Unmarshal(good.encodedInfo, &info));
  info.counter++;
  CHECK_CODE(update(proto::Marshal(info).first, good.tag), errCodeInvalidSignature);
  info.counter--;
  info.epoch->bytes[0] ^= 1;
  CHECK_CODE(update(proto::Marshal(info).first, good.tag), errCodeInvalidSignature);

  // Not a protobuf, first with the wrong tag and then with the right one
  bytes broken = good.encodedInfo;
  broken[0] ^= 1;
  const ByteView name = p.verifier->verifierName;
  CHECK_CODE(update(broken, good.tag), errCodeInvalidSignature);
  CHECK_CODE(NewAuthenticatedSigner(*p.signerKey, name, challenge, broken, good.tag).second, errCodeDecoding);
  CHECK_CODE(NewAuthenticatedSigner(*p.signerKey, name, challenge, good.encodedInfo, tag).second,
             errCodeInvalidSignature);
  CHECK_CODE(update(broken, p.verifier->session->SessionInfoHMAC(name, challenge, broken).first), errCodeDecoding);
}

TEST(UpdateSessionInfoBadPublicKey) {
  auto p = getVerifierAndSigner();
  const bytes challenge{0, 1, 2, 3, 4, 5, 6, 7};
  auto imposterKey = NewECDHPrivateKey().first;
  auto imposter =
      NewVerifier(*imposterKey, p.verifier->verifierName, testVerifierDomain, p.signer->session->LocalPublicBytes())
          .first;
  SignedInfo info = imposter->SignedSessionInfo(challenge);
  CHECK_CODE(p.signer->UpdateSignedSessionInfo(challenge, info.encodedInfo, info.tag), errCodeInvalidSignature);
  const bytes tag = p.verifier->session->SessionInfoHMAC(p.verifier->verifierName, challenge, info.encodedInfo).first;
  CHECK_CODE(p.signer->UpdateSignedSessionInfo(challenge, info.encodedInfo, tag), errCodeUnknownKey);
}

TEST(RemotePublicKey) {
  auto p = getVerifierAndSigner();
  CHECK(Equal(proto::GetBytes(p.verifier->SessionInfo().publicKey), p.signer->RemotePublicKeyBytes()));
}

TEST(UpdateInvalidSessionInfo) {
  auto p = getVerifierAndSigner();
  const std::string challenge = "challenge";
  SignedInfo info = p.verifier->SignedSessionInfo(AsBytes(challenge));
  auto message = getTestMessage(), message2 = getTestMessage();
  CHECK_OK(p.signer->Encrypt(&message, go::seconds(1)));
  VERIFY(*p.verifier, message, errCodeOk, false);
  CHECK_OK(p.signer->Encrypt(&message2, go::seconds(1)));
  // The verifier must not roll back its counter because of stale session info
  CHECK_OK(p.signer->UpdateSignedSessionInfo(AsBytes(challenge), info.encodedInfo, info.tag));
  VERIFY(*p.verifier, message, errCodeInvalidToken, true);
  VERIFY(*p.verifier, message2, errCodeOk, false);
}

TEST(SignerCounterRollover) {
  auto p = getVerifierAndSigner();
  auto info = p.verifier->SessionInfo();
  info.counter = 0xFFFFFFFF;
  CHECK_OK(p.signer->UpdateSessionInfo(info));
  for (int i = 0; i < 2; i++) {
    auto message = getTestMessage();
    CHECK_CODE(p.signer->Encrypt(&message, go::seconds(1)), errCodeInvalidToken);
  }
}

TEST(SetSessionInfo) {
  auto p = getVerifierAndSigner();
  bytes challenge{1, 2, 3, 4, 5};
  auto message = getTestMessage();
  CHECK_OK(p.verifier->SetSessionInfo(challenge, &message));
  const ByteView tag = proto::GetBytes(message.sub_sigData.signature_data.sig_type.session_info_tag.tag);
  CHECK_OK(p.signer->UpdateSignedSessionInfo(challenge, universal::GetSessionInfo(message), tag));
  challenge[0] ^= 1;
  CHECK(p.signer->UpdateSignedSessionInfo(challenge, universal::GetSessionInfo(message), tag) != nullptr);
}

TEST(InvalidExpirationTime) {
  auto p = getVerifierAndSigner();
  auto message = getTestMessage();
  CHECK(p.signer->Encrypt(&message, 2 * epochLength) != nullptr);
}

// ---- verifier_test.go ----

TEST(ValidGCMEncryption) {
  auto p = getVerifierAndSigner();
  auto message = getTestMessage();
  CHECK_OK(p.signer->Encrypt(&message, go::minutes(1)));
  VERIFY(*p.verifier, message, errCodeOk, false);
  VERIFY(*p.verifier, message, errCodeInvalidToken, true);  // Replay attack
}

// Each of these changes one thing after the message was encrypted.
TEST(GCMTampering) {
  using Change = void (*)(Verifier &, universal::RoutableMessage &);
  const auto badLength = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_IV_INCORRECT_LENGTH;
  const struct {
    const char *name;
    Change change;
    int code;
    bool info;
  } tests[] = {
      {"flags", [](Verifier &, auto &m) { m.flags = 1; }, errCodeInvalidSignature, true},
      {"wrong domain", [](Verifier &v, auto &) { v.domain = infotainment; }, errCodeInvalidDomain, false},
      {"broadcast", [](Verifier &v, auto &) { v.domain = UniversalMessage_Domain_DOMAIN_BROADCAST; }, errCodeOk, false},
      {"no destination", [](Verifier &, auto &m) { m.has_to_destination = false; }, errCodeInvalidDomain, false},
      {"no epoch", [](Verifier &, auto &m) { proto::SetBytes(gcmOf(m).epoch, {}); }, errCodeOk, false},
      {"domain out of range",
       [](Verifier &v, auto &m) {
         v.domain = UniversalMessage_Domain_DOMAIN_BROADCAST;
         const int32_t domain = 256;  // not a value of the enum, but it can arrive in a message
         std::memcpy(&m.to_destination.sub_destination.domain, &domain, sizeof(domain));
       },
       errCodeInvalidDomain, false},
      {"routing address",
       [](Verifier &, auto &m) {
         universal::SetRoutingAddress(&m.has_to_destination, &m.to_destination, bytes{1, 2, 3});
       },
       errCodeInvalidDomain, false},
      {"ciphertext", [](Verifier &, auto &m) { m.payload.protobuf_message_as_bytes->bytes[0] ^= 1; },
       errCodeInvalidSignature, true},
      {"counter", [](Verifier &, auto &m) { gcmOf(m).counter++; }, errCodeInvalidSignature, true},
      {"expired", [](Verifier &v, auto &) { v.timeZero -= go::hours(1); }, errCodeExpired, true},
      {"epoch", [](Verifier &v, auto &) { v.epoch[0] ^= 1; }, errCodeInvalidEpoch, true},
      {"no parameters", [](Verifier &, auto &m) { universal::NewSignatureData(&m, 0); }, errCodeBadParameter, false},
      {"no signature", [](Verifier &, auto &m) { universal::ClearSignatureData(&m); }, errCodeBadParameter, false},
      {"long nonce", [](Verifier &, auto &m) { proto::SetBytes(gcmOf(m).nonce, bytes(13)); }, badLength, true},
      {"short nonce", [](Verifier &, auto &m) { proto::SetBytes(gcmOf(m).nonce, bytes(1)); }, badLength, true},
      {"no nonce", [](Verifier &, auto &m) { proto::SetBytes(gcmOf(m).nonce, {}); }, badLength, true},
      {"no tag", [](Verifier &, auto &m) { proto::SetBytes(gcmOf(m).tag, {}); }, errCodeInvalidSignature, true},
  };
  for (const auto &t : tests) {
    auto p = getVerifierAndSigner();
    auto message = getTestMessage();
    CHECK_OK(p.signer->Encrypt(&message, go::minutes(1)));
    t.change(*p.verifier, message);
    const int before = testing::failures;
    VERIFY(*p.verifier, message, t.code, t.info);
    if (testing::failures != before)
      std::printf("    ^ %s\n", t.name);
  }
}

TEST(InvalidVerifierInputs) {
  auto p = getVerifierAndSigner();
  const bytes longName(500);
  CHECK_IS(p.verifier->SignedSessionInfo(longName).err, ErrMetadataFieldTooLong);
  auto key = NewECDHPrivateKey().first;
  CHECK_IS(NewVerifier(*key, longName, testVerifierDomain, p.signer->session->LocalPublicBytes()).second,
           ErrMetadataFieldTooLong);
  auto info = p.verifier->SessionInfo();
  CHECK_IS(NewSigner(*key, longName, info).second, ErrMetadataFieldTooLong);
  p.signer->verifierName.assign(256, 0);
  SignedInfo update = p.verifier->SignedSessionInfo(bytes(5));
  CHECK_IS(p.signer->UpdateSignedSessionInfo(bytes(5), update.encodedInfo, update.tag), ErrMetadataFieldTooLong);
  info.publicKey->bytes[1] ^= 1;
  CHECK_CODE(NewSigner(*key, bytes(3), info).second, errCodeBadParameter);
  bytes signerPublic(p.signerKey->PublicBytes().begin(), p.signerKey->PublicBytes().end());
  signerPublic[1] ^= 1;
  CHECK_CODE(NewVerifier(*p.verifierKey, bytes(3), testVerifierDomain, signerPublic).second, errCodeBadParameter);
}

TEST(GCMEpochRotation) {
  auto p = getVerifierAndSigner();
  const auto before = p.verifier->SessionInfo();
  p.signer->counter = 0xFFFFFFFE;
  auto message = getTestMessage();
  CHECK_OK(p.signer->Encrypt(&message, go::minutes(1)));
  VERIFY(*p.verifier, message, errCodeOk, false);
  CHECK(!Equal(proto::GetBytes(before.epoch), proto::GetBytes(p.verifier->SessionInfo().epoch)));
}

TEST(GCMOutOfOrderMessage) {
  auto p = getVerifierAndSigner();
  const auto tooLong = UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_TIME_TO_LIVE_TOO_LONG;
  auto message = getTestMessage(), message2 = getTestMessage(), message3 = getTestMessage();
  CHECK_OK(p.signer->Encrypt(&message, go::minutes(1)));
  CHECK_OK(p.signer->Encrypt(&message2, go::minutes(1)));
  VERIFY(*p.verifier, message2, errCodeOk, false);
  VERIFY(*p.verifier, message, tooLong, true);
  CHECK_OK(p.signer->encryptWithCounter(&message3, go::hours(1), 0));
  VERIFY(*p.verifier, message3, tooLong, true);
}

TEST(EpochChange) {
  auto p = getVerifierAndSigner();
  auto message = getTestMessage();
  CHECK_OK(p.signer->Encrypt(&message, go::seconds(1)));
  VERIFY(*p.verifier, message, errCodeOk, false);

  // Vehicle resets (but keeps same key)
  auto verifier =
      NewVerifier(*p.verifierKey, p.verifier->verifierName, testVerifierDomain, p.signerKey->PublicBytes()).first;
  message = getTestMessage();
  CHECK_OK(p.signer->Encrypt(&message, go::seconds(1)));
  VERIFY(*verifier, message, errCodeInvalidEpoch, true);

  const bytes challenge{9, 8, 7};
  SignedInfo info = verifier->SignedSessionInfo(challenge);
  CHECK_OK(p.signer->UpdateSignedSessionInfo(challenge, info.encodedInfo, info.tag));
  message = getTestMessage();
  CHECK_OK(p.signer->Encrypt(&message, go::seconds(1)));
  VERIFY(*verifier, message, errCodeOk, false);
}

TEST(GCMInvalidTime) {
  auto p = getVerifierAndSigner();
  auto message = getTestMessage();
  epochLength += go::hours(1);
  CHECK_OK(p.signer->Encrypt(&message, epochLength - go::minutes(1)));
  epochLength -= go::hours(1);
  VERIFY(*p.verifier, message, errCodeBadParameter, true);
}

TEST(GCMKnown) {
  auto key = UnmarshalECDHPrivateKey(unhex("9d9c5e86d5a83057965ca94b5faeff116c275d08ca91e839bd2dea59c2229b81"));
  REQUIRE(key != nullptr);
  const std::string vin = "testvin";
  auto [verifier, err] = NewVerifier(
      *key, AsBytes(vin), testVerifierDomain,
      unhex("0450444fabe062f6ffc59de654373e1aa84aa4f053f365f3746fbaaa8ad5d5875e8279ba379b4788e9148f5000bd1fe085d18925e8"
            "d047239cfa0d9cd23417b714"));
  REQUIRE(err == nullptr);
  const bytes epoch = unhex("eaabe301b4b4a1243118a40825220115");
  std::copy(epoch.begin(), epoch.end(), verifier->epoch.begin());
  universal::RoutableMessage message;
  REQUIRE(proto::Unmarshal(
              unhex("320208023a0208005259296d587d130d34d74d6d5c628c73c1f8ef99cc4ae1c95b97671474980ccc7946a90a2f7971a5c8"
                    "37b96c9cc1e8075d1aab92bc8557b7fdf2dcf9ddbb90e236246db699788e585e8b0ea84752e0090cc80c4384d27ca6fcdd"
                    "216a470a061204bb0ca3712a3d0a10eaabe301b4b4a1243118a40825220115120c45d29af664e2ff8fd49218b718ffffff"
                    "ff0f2550c300002a106d846705ba5c143f94257275a2ca701f"),
              &message) == nullptr);
  auto [plaintext, verifyErr] = verifier->Verify(message);
  CHECK_OK(verifyErr);
  CHECK(Hex(plaintext) ==
        "82014a2a480a430a41044b96809e66821b4553ff2b427a52d50843a2f718fd56f2ad93d46a8b1db74dd6190f20b6b82e85a8eac40e867b9a"
        "0cf74f364f03e9946e25ceee9934b19cb603120102ca01090a077465737476696e");
}

TEST(GCMWindow) {
  const auto duration = go::seconds(maxSecondsWithoutCounter - 2);
  auto p = getVerifierAndSigner();
  for (uint32_t k = 0; k < 3 * windowSize; k++) {
    std::vector<universal::RoutableMessage> messages(windowSize);
    for (auto &message : messages) {
      message = getTestMessage();
      CHECK_OK(p.signer->Encrypt(&message, duration));
    }
    for (uint32_t i = 0; i <= k; i++) {
      auto message = getTestMessage();
      CHECK_OK(p.signer->Encrypt(&message, duration));
      VERIFY(*p.verifier, message, errCodeOk, false);
    }
    for (uint32_t i = 0; i < windowSize; i++) {
      const uint32_t j = ((i + 1) * 97) % windowSize;
      if (j >= k)
        VERIFY(*p.verifier, messages[j], errCodeOk, false);
      VERIFY(*p.verifier, messages[j], errCodeInvalidToken, true);
    }
  }
}

TEST(ProvideHandle) {
  auto p = getVerifierAndSigner();
  p.verifier->AssignHandle(0xDEADBEEF);
  CHECK(p.verifier->SessionInfo().handle == 0xDEADBEEF);
}

TEST(VerifierEncryption) {
  auto p = getVerifierAndSigner();
  for (const bytes &payload : {testMessagePlaintext, bytes{}}) {
    auto message = messageTo(testVerifierDomain, payload);
    universal::SetDomain(&message.has_from_destination, &message.from_destination, testVerifierDomain);
    bytes id{1, 2, 3};
    CHECK_OK(p.verifier->Encrypt(&message, id, 4));
    CHECK(payload.empty() || !Equal(payload, universal::GetProtobufMessageAsBytes(message)));
    id[0] ^= 1;
    CHECK(p.signer->Decrypt(&message, id).second != nullptr);
    id[0] ^= 1;

    auto &nonce = message.sub_sigData.signature_data.sig_type.AES_GCM_Response_data.nonce;
    const bytes goodNonce = proto::CopyBytes(nonce);
    const bytes ciphertext = proto::CopyBytes(message.payload.protobuf_message_as_bytes);
    for (size_t length : {13, 1}) {
      proto::SetBytes(nonce, bytes(length));
      CHECK_CODE(p.signer->Decrypt(&message, id).second,
                 UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_IV_INCORRECT_LENGTH);
    }
    proto::SetBytes(nonce, goodNonce);
    const bytes name = p.signer->verifierName;
    p.signer->verifierName.assign(256, 'x');
    CHECK_IS(p.signer->Decrypt(&message, id).second, ErrMetadataFieldTooLong);
    p.signer->verifierName = name;
    CHECK(Equal(ciphertext, universal::GetProtobufMessageAsBytes(message)));

    auto [counter, err] = p.signer->Decrypt(&message, id);
    CHECK_OK(err);
    CHECK(counter == 4 && Equal(payload, universal::GetProtobufMessageAsBytes(message)));
  }
}
