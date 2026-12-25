// Port of pkg/vehicle/vehicle.go

#include "pkg/vehicle/vehicle.h"

namespace tesla::vehicle {

std::pair<std::unique_ptr<Vehicle>, error> NewVehicle(connector::Connector *conn,
                                                      std::shared_ptr<authentication::ECDHPrivateKey> privateKey) {
  auto vehicle = std::make_unique<Vehicle>();
  vehicle->vin = conn->VIN();
  vehicle->conn = conn;
  vehicle->authMethod = conn->PreferredAuthMethod();
  vehicle->keyAvailable = privateKey != nullptr;
  auto [dispatch, err] = dispatcher::New(conn, std::move(privateKey));
  if (err != nullptr)
    return {nullptr, err};
  vehicle->dispatcher = std::move(dispatch);
  return {std::move(vehicle), nullptr};
}

std::pair<signatures::SessionInfo, error> Vehicle::SessionInfo(const Context &ctx, ByteView publicKey,
                                                                Domain domain) {
  signatures::SessionInfo info;
  auto request = dispatcher::SessionInfoRequest(domain, publicKey);
  auto [recv, err] = this->dispatcher->Send(ctx, &request, AuthMethod::None);
  if (err != nullptr)
    return {std::move(info), err};
  if (go::Select(this->dispatcher.get(), recv->Recv(), ctx.Done()) == 1)
    return {std::move(info), ctx.Err()};
  const auto reply = recv->Recv().TryRecv();
  if (!reply.has_value())
    return {std::move(info), protocol::ErrNotConnected};
  if (error replyErr = protocol::GetError(*reply))
    return {std::move(info), replyErr};
  const ByteView infoBytes = universal::GetSessionInfo(*reply);
  if (infoBytes.data() == nullptr)
    return {std::move(info), protocol::ErrBadResponse};
  err = proto::Unmarshal(infoBytes, &info);
  return {std::move(info), err};
}

error Vehicle::StartSession(const Context &ctx, const std::vector<Domain> &domains) {
  while (true) {
    error err = this->dispatcher->StartSessions(ctx, domains);
    if (!protocol::ShouldRetry(err))
      return err;
    if (go::Select(this->dispatcher.get(), ctx.Done(), go::After(this->dispatcher->RetryInterval())) == 0)
      return ctx.Err();
  }
}

void Vehicle::Disconnect() {
  this->dispatcher->Stop();
  if (this->conn != nullptr)
    this->conn->Close();
}

dispatcher::ReceiverResult Vehicle::getReceiver(const Context &ctx, Domain domain, ByteView payload,
                                                AuthMethod auth) {
  universal::RoutableMessage message;
  universal::SetDomain(&message.has_to_destination, &message.to_destination, domain);
  universal::SetProtobufMessageAsBytes(&message, payload);
  message.flags = this->Flags;
  return this->dispatcher->Send(ctx, &message, auth);
}

std::pair<bytes, error> Vehicle::trySend(const Context &ctx, Domain domain, ByteView payload, AuthMethod auth) {
  auto [recv, err] = this->getReceiver(ctx, domain, payload, auth);
  if (err != nullptr)
    return {bytes{}, err};
  if (go::Select(this->dispatcher.get(), recv->Recv(), ctx.Done()) == 1)
    return {bytes{}, std::make_shared<protocol::CommandError>(ctx.Err(), true, true)};
  const auto response = recv->Recv().TryRecv();
  if (!response.has_value())
    return {bytes{}, protocol::ErrNotConnected};
  const ByteView data = universal::GetProtobufMessageAsBytes(*response);
  return {bytes(data.begin(), data.end()), protocol::GetError(*response)};
}

dispatcher::ReceiverResult Vehicle::SendMessage(const Context &ctx, universal::RoutableMessage *message) {
  return this->dispatcher->Send(ctx, message, AuthMethod::None);
}

std::pair<bytes, error> Vehicle::Send(const Context &ctx, Domain domain, ByteView payload, AuthMethod auth) {
  while (true) {
    auto [response, err] = this->trySend(ctx, domain, payload, auth);
    if (err == nullptr)
      return {std::move(response), nullptr};
    if (!protocol::ShouldRetry(err))
      return {bytes{}, err};
    if (go::Select(this->dispatcher.get(), ctx.Done(), go::After(this->dispatcher->RetryInterval())) == 0)
      return {bytes{}, ctx.Err()};
  }
}

}  // namespace tesla::vehicle
