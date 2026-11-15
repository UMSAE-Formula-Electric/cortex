#ifndef CORTEX_RSLIDAR_RSLIDAR_DRIVER_UDP_RECEIVER_HPP
#define CORTEX_RSLIDAR_RSLIDAR_DRIVER_UDP_RECEIVER_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace cortex_rslidar::rslidar_driver
{
/// Owns one UDP socket bound to a local port on every network interface.
class UdpReceiver
{
public:
  /// @throws std::system_error if the socket cannot be created or the port cannot be bound.
  explicit UdpReceiver(std::uint16_t port);
  ~UdpReceiver();

  UdpReceiver(const UdpReceiver &) = delete;
  UdpReceiver & operator=(const UdpReceiver &) = delete;

  /**
   * @brief Waits for the next datagram.
   *
   * @param buffer   Where the datagram payload is written. Longer datagrams are truncated.
   * @param timeout  How long to wait before giving up.
   * @return Number of bytes written to buffer, or 0 if nothing arrived in time.
   * @throws std::system_error if the socket fails.
   */
  std::size_t receive(std::span<std::uint8_t> buffer, std::chrono::milliseconds timeout);

private:
  int socket_{-1};
};

}  // namespace cortex_rslidar::rslidar_driver

#endif  // CORTEX_RSLIDAR_RSLIDAR_DRIVER_UDP_RECEIVER_HPP
