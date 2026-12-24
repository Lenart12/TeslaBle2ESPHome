#include "pkg/protocol/error.h"

namespace tesla::protocol {

const error ErrBusy = NewError("vehicle busy or finishing wake-up", false, true);
const error ErrUnknown = NewError("vehicle responded with an unrecognized status code", false, false);
const error ErrNotConnected = NewError("vehicle not connected", false, false);
const error ErrNoSession =
    NewError("cannot send authenticated command before establishing a vehicle session", false, false);
const error ErrRequiresKey = NewError("no private key available", false, false);
const error ErrKeyNotPaired =
    NewError("vehicle rejected request: your public key has not been paired with the vehicle", false, false);
const error ErrBadResponse = errors::New("invalid response");
const error ErrRequiresEncryption =
    errors::New("command should not be sent in plaintext or encrypted with an unauthenticated public key");
const error ErrNoDecryptionContext = errors::New("could not decrypt vehicle response without a session");
const error ErrPlaintextResponse = errors::New("reply to an authenticated command is not encrypted");
const error ErrReplayedResponse = errors::New("received vehicle response with duplicate counter");

const void *Error::TypeID() {
  static const char id = 0;
  return &id;
}

error NewError(std::string message, bool mayHaveSucceeded, bool temporary) {
  return std::make_shared<CommandError>(errors::New(std::move(message)), mayHaveSucceeded, temporary);
}

std::string KeychainError::String() const {
  return std::string("keychain operation failed: ") + VCSEC_WhitelistOperation_information_E_name(this->Code);
}

bool MayHaveSucceeded(const error &err) {
  const auto *commErr = errors::As<Error>(err);
  return commErr != nullptr && commErr->MayHaveSucceeded();
}

bool Temporary(const error &err) {
  const auto *commErr = errors::As<Error>(err);
  return commErr != nullptr && commErr->Temporary();
}

bool ShouldRetry(const error &err) {
  const auto *e = errors::As<Error>(err);
  return e != nullptr && !e->MayHaveSucceeded() && e->Temporary();
}

bool IsNominalError(const error &err) { return errors::As<NominalError>(err) != nullptr; }

std::string NominalVCSECError::String() const {
  return std::string("vcsec could not execute command: ") + Errors_GenericError_E_name(this->Details.genericError);
}

bool RoutableMessageError::MayHaveSucceeded() const {
  return this->Code == UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_NONE ||
         this->Code == UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_RESPONSE_MTU_EXCEEDED;
}

bool RoutableMessageError::Temporary() const {
  // These errors can sometimes be remedied if the client retries the command, possibly after using an error message to
  // update session state.
  switch (this->Code) {
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_BUSY:
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_TIMEOUT:
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INVALID_SIGNATURE:
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INVALID_TOKEN_OR_COUNTER:
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INTERNAL:
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_INCORRECT_EPOCH:
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_TIME_EXPIRED:
    case UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_TIME_TO_LIVE_TOO_LONG:
      return true;
    default:
      return false;
  }
}

std::string RoutableMessageError::String() const {
  const std::string name = UniversalMessage_MessageFault_E_name(this->Code);
  return name == "unknown" ? "unrecognized error code " + std::to_string(int(this->Code)) : name;
}

error GetError(const universal::RoutableMessage &u) {
  if (const auto fault = universal::GetSignedMessageFault(u);
      fault != UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_NONE) {
    // This fault is relatively common but doesn't have a very enlightening error message, so we override it with a more
    // descriptive one.
    if (fault == UniversalMessage_MessageFault_E_MESSAGEFAULT_ERROR_UNKNOWN_KEY_ID)
      return ErrKeyNotPaired;
    return std::make_shared<RoutableMessageError>(fault);
  }
  if (const ByteView encodedSessionInfo = universal::GetSessionInfo(u); encodedSessionInfo.data() != nullptr) {
    signatures::SessionInfo sessionInfo;
    if (proto::Unmarshal(encodedSessionInfo, &sessionInfo) != nullptr)
      return ErrBadResponse;
    switch (sessionInfo.status) {
      case Signatures_Session_Info_Status_SESSION_INFO_STATUS_OK:
        break;
      case Signatures_Session_Info_Status_SESSION_INFO_STATUS_KEY_NOT_ON_WHITELIST:
        return ErrKeyNotPaired;
      default:
        return ErrUnknown;
    }
  }
  if (!u.has_signedMessageStatus)
    return nullptr;
  switch (u.signedMessageStatus.operation_status) {
    case UniversalMessage_OperationStatus_E_OPERATIONSTATUS_OK:
      return nullptr;
    case UniversalMessage_OperationStatus_E_OPERATIONSTATUS_WAIT:
      return ErrBusy;
    case UniversalMessage_OperationStatus_E_OPERATIONSTATUS_ERROR:
      return nullptr;  // like Tesla's code: the payload explains the error
    default:
      return ErrUnknown;
  }
}

}  // namespace tesla::protocol
