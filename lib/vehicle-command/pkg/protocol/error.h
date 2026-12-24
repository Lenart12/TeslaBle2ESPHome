#pragma once
// Port of pkg/protocol/error.go, without the errors that nothing here returns: ErrUnpexpectedPublicKey,
// ErrProtocolNotSupported and ErrRequiresBLE.

#include "internal/authentication/crypto.h"
#include "pkg/protocol/protobuf/messages.h"

namespace tesla::protocol {

/// Exposes methods useful for categorizing errors.
class Error : public tesla::Error {
 public:
  /// True if the error was triggered by a command that might have been executed. For example, if a client times out
  /// while waiting for a response, then the client cannot tell if the command was received. (Not all timeouts mean the
  /// command MayHaveSucceeded.)
  virtual bool MayHaveSucceeded() const = 0;
  /// True if the error might be the result of a transient condition. For example, it's not unusual for the car to return
  /// Busy errors if it's in the process of waking from sleep and the services responsible for executing the command are
  /// not yet running.
  virtual bool Temporary() const = 0;

  static const void *TypeID();
  const void *As(const void *id) const override { return id == TypeID() ? this : nullptr; }
};

/// Adds errors::As support for T itself.
template<typename T> class ErrorType : public Error {
 public:
  static const void *TypeID() {
    static const char id = 0;
    return &id;
  }
  const void *As(const void *id) const override {
    return id == TypeID() ? static_cast<const void *>(static_cast<const T *>(this)) : Error::As(id);
  }
};

/// A resource is temporarily unavailable.
extern const error ErrBusy;
/// The client received an unrecognized error code.
extern const error ErrUnknown;
/// The vehicle could not be reached.
extern const error ErrNotConnected;
/// The client has not established a session with the vehicle. You may have forgotten to call StartSession.
extern const error ErrNoSession;
/// A client tried to send a command without an ECDHPrivateKey.
extern const error ErrRequiresKey;
/// A client tried to perform an operation with an invalid public key. Public keys are NIST-P256 EC keys, encoded in
/// uncompressed form.
inline const error &ErrInvalidPublicKey = authentication::ErrInvalidPublicKey;
extern const error ErrKeyNotPaired;
extern const error ErrBadResponse;
extern const error ErrRequiresEncryption;
extern const error ErrNoDecryptionContext;
/// The client received multiple responses from the vehicle with the same response counter. This could be benign, as the
/// network may have reattempted transmission.
extern const error ErrReplayedResponse;
extern const error ErrPlaintextResponse;  // Not in Go

class CommandError : public ErrorType<CommandError> {
 public:
  CommandError(error err, bool possible_success, bool possible_temporary)
      : Err(std::move(err)), PossibleSuccess(possible_success), PossibleTemporary(possible_temporary) {}
  std::string String() const override { return this->Err->String(); }
  error Unwrap() const override { return this->Err; }
  bool MayHaveSucceeded() const override { return this->PossibleSuccess; }
  bool Temporary() const override { return this->PossibleTemporary; }

  error Err;
  bool PossibleSuccess;
  bool PossibleTemporary;
};

error NewError(std::string message, bool mayHaveSucceeded, bool temporary);

/// An error that occurred while trying to modify a vehicle's keychain.
class KeychainError : public ErrorType<KeychainError> {
 public:
  explicit KeychainError(VCSEC_WhitelistOperation_information_E code) : Code(code) {}
  std::string String() const override;
  bool MayHaveSucceeded() const override { return false; }
  bool Temporary() const override { return false; }

  VCSEC_WhitelistOperation_information_E Code;
};

/// True if the command may have been executed but the client did not receive a confirmation from the vehicle.
bool MayHaveSucceeded(const error &err);
/// True if the command failed due to possibly transient conditions that do not require user action to resolve.
bool Temporary(const error &err);
/// True if the client should retry to issue the command that triggered an error.
bool ShouldRetry(const error &err);

/// The vehicle received and authenticated a command, but could not execute it.
class NominalError : public ErrorType<NominalError> {
 public:
  explicit NominalError(error details) : Details(std::move(details)) {}
  std::string String() const override { return this->Details->String(); }
  error Unwrap() const override { return this->Details; }
  bool MayHaveSucceeded() const override { return protocol::MayHaveSucceeded(this->Details); }
  bool Temporary() const override { return protocol::Temporary(this->Details); }

  error Details;
};

bool IsNominalError(const error &err);

/// The vehicle security controller received and authenticated a command, but could not execute it.
class NominalVCSECError : public ErrorType<NominalVCSECError> {
 public:
  explicit NominalVCSECError(const Errors_NominalError &details) : Details(details) {}
  std::string String() const override;
  bool MayHaveSucceeded() const override { return false; }
  bool Temporary() const override { return false; }

  Errors_NominalError Details;
};

/// Represents a protocol-layer error.
class RoutableMessageError : public ErrorType<RoutableMessageError> {
 public:
  explicit RoutableMessageError(universal::MessageFault_E code) : Code(code) {}
  std::string String() const override;
  bool MayHaveSucceeded() const override;
  bool Temporary() const override;

  universal::MessageFault_E Code;
};

/// Translates a RoutableMessage into an appropriate error, returning nil if it did not contain an error.
error GetError(const universal::RoutableMessage &u);

}  // namespace tesla::protocol
