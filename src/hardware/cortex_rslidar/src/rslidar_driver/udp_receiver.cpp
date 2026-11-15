#include "cortex_rslidar/rslidar_driver/udp_receiver.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <system_error>

namespace cortex_rslidar::rslidar_driver
{
namespace
{
/// A full M1 scan is about 760 kB. The kernel default (about 200 kB) drops packets whenever the
/// receive thread is descheduled for a few milliseconds, so ask for room for several scans. The
/// kernel caps the request at net.core.rmem_max.
constexpr int kReceiveBufferBytes = 4 * 1024 * 1024;

std::system_error last_socket_error(const char * what)
{
  return std::system_error{errno, std::generic_category(), what};
}
}  // namespace

UdpReceiver::UdpReceiver(std::uint16_t port) : socket_{::socket(AF_INET, SOCK_DGRAM, 0)}
{
  if (socket_ < 0) {
    throw last_socket_error("cannot create UDP socket");
  }

  int enable = 1;
  ::setsockopt(socket_, SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable));
  ::setsockopt(socket_, SOL_SOCKET, SO_RCVBUF, &kReceiveBufferBytes, sizeof(kReceiveBufferBytes));

  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_ANY);
  address.sin_port = htons(port);
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-cstyle-cast): the sockets API requires this cast.
  if (::bind(socket_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
    std::system_error error = last_socket_error("cannot bind UDP port");
    ::close(socket_);
    throw error;
  }
}

UdpReceiver::~UdpReceiver()
{
  ::close(socket_);
}

std::size_t UdpReceiver::receive(std::span<std::uint8_t> buffer, std::chrono::milliseconds timeout)
{
  pollfd poll_descriptor{socket_, POLLIN, 0};
  int ready = ::poll(&poll_descriptor, 1, static_cast<int>(timeout.count()));
  if (ready == 0 || (ready < 0 && errno == EINTR)) {
    return 0;
  }
  if (ready < 0) {
    throw last_socket_error("poll on UDP socket failed");
  }

  ssize_t received = ::recv(socket_, buffer.data(), buffer.size(), 0);
  if (received < 0) {
    if (errno == EINTR || errno == EAGAIN) {
      return 0;
    }
    throw last_socket_error("recv on UDP socket failed");
  }
  return static_cast<std::size_t>(received);
}

}  // namespace cortex_rslidar::rslidar_driver
