#ifndef CORTEX_RSLIDAR_RSLIDAR_DRIVER_M1_PROTOCOL_HPP
#define CORTEX_RSLIDAR_RSLIDAR_DRIVER_M1_PROTOCOL_HPP

#include <array>
#include <cstddef>
#include <cstdint>

/**
 * @file
 * @brief Wire format of the MSOP (Main data Stream Output Protocol) packets sent by the
 * RoboSense RS-LiDAR-M1 and M1 Plus, as described in the sensor's user manual.
 *
 * One UDP packet is 1210 bytes, all multi-byte fields big-endian:
 *
 *   header   32 bytes   magic, packet sequence number, return mode, UTC timestamp, ...
 *   blocks   25 x 47    each block: time offset, return number, then 5 channels
 *   tail      3 bytes   reserved
 *
 * Each channel is one laser return from one of the sensor's five scan regions:
 *
 *   distance   uint16   in units of 5 mm, 0 means no return
 *   pitch      uint16   elevation, hundredths of a degree, offset by 32768
 *   yaw        uint16   azimuth, hundredths of a degree, offset by 32768
 *   intensity  uint8
 *   (2 more bytes: point attribute and elongation, unused here)
 *
 * A full scan ("frame") is 630 packets at 10 Hz in single return mode. The sequence number
 * counts the packets of a frame starting at 1.
 */
namespace cortex_rslidar::rslidar_driver::m1_protocol
{
inline constexpr std::size_t kPacketSize = 1210;
inline constexpr std::array<std::uint8_t, 4> kPacketMagic{0x55, 0xAA, 0x5A, 0xA5};

inline constexpr std::size_t kSequenceNumberOffset = 4;
inline constexpr std::size_t kTimestampOffset = 10;
inline constexpr std::size_t kTimestampSecondsSize = 6;
inline constexpr std::size_t kTimestampMicrosecondsSize = 4;

inline constexpr std::size_t kHeaderSize = 32;
inline constexpr std::size_t kBlocksPerPacket = 25;
inline constexpr std::size_t kBlockSize = 47;
inline constexpr std::size_t kBlockHeaderSize = 2;
inline constexpr std::size_t kChannelsPerBlock = 5;
inline constexpr std::size_t kChannelSize = 9;
inline constexpr std::size_t kPointsPerPacket = kBlocksPerPacket * kChannelsPerBlock;

inline constexpr std::size_t kChannelDistanceOffset = 0;
inline constexpr std::size_t kChannelPitchOffset = 2;
inline constexpr std::size_t kChannelYawOffset = 4;
inline constexpr std::size_t kChannelIntensityOffset = 6;

inline constexpr float kDistanceResolutionM = 0.005F;
inline constexpr int kAngleOffset = 32768;
inline constexpr int kAngleUnitsPerDegree = 100;

inline constexpr std::size_t kPacketsPerFrameSingleReturn = 630;

static_assert(kHeaderSize + kBlocksPerPacket * kBlockSize + 3 == kPacketSize);
static_assert(kBlockHeaderSize + kChannelsPerBlock * kChannelSize == kBlockSize);

inline std::uint16_t read_uint16(const std::uint8_t * bytes)
{
  return static_cast<std::uint16_t>((static_cast<unsigned>(bytes[0]) << 8U) | bytes[1]);
}

inline void write_uint16(std::uint8_t * bytes, std::uint16_t value)
{
  bytes[0] = static_cast<std::uint8_t>(value >> 8U);
  bytes[1] = static_cast<std::uint8_t>(value & 0xFFU);
}

/// @return Byte offset of a channel inside a packet.
inline constexpr std::size_t channel_offset(std::size_t block_index, std::size_t channel_index)
{
  return kHeaderSize + block_index * kBlockSize + kBlockHeaderSize + channel_index * kChannelSize;
}

}  // namespace cortex_rslidar::rslidar_driver::m1_protocol

#endif  // CORTEX_RSLIDAR_RSLIDAR_DRIVER_M1_PROTOCOL_HPP
