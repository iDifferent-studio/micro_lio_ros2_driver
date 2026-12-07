#ifndef MICRO_LIO_USB_PROTOCOL_HPP
#define MICRO_LIO_USB_PROTOCOL_HPP

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace usb_protocol
{
constexpr std::size_t header_size = 24U;
constexpr std::size_t crc_size = 4U;
constexpr std::size_t calibration_size = 2332U;
constexpr std::uint8_t response_type = 4U;

inline std::uint32_t crc32(const std::uint8_t *data, std::size_t size)
{
  std::uint32_t crc = 0xffffffffU;
  for(std::size_t i = 0; i < size; ++i)
  {
    crc ^= data[i];
    for(unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1U) ^ ((crc & 1U) ? 0xedb88320U : 0U);
  }
  return crc ^ 0xffffffffU;
}

inline std::uint32_t read_u32(const std::uint8_t *data)
{
  return static_cast<std::uint32_t>(data[0]) |
         (static_cast<std::uint32_t>(data[1]) << 8U) |
         (static_cast<std::uint32_t>(data[2]) << 16U) |
         (static_cast<std::uint32_t>(data[3]) << 24U);
}

inline std::vector<std::uint8_t> command(std::uint8_t address, std::uint8_t argument = 0U)
{
  std::vector<std::uint8_t> result{'M', 'L', 'I', 'O', 2U, address};
  if(address < 0xa0U)
    result.push_back(argument);
  const auto crc = crc32(result.data(), result.size());
  for(unsigned shift = 0; shift < 32; shift += 8)
    result.push_back(static_cast<std::uint8_t>(crc >> shift));
  return result;
}

enum class FrameStatus { incomplete, invalid, ready };

inline FrameStatus next_frame(std::vector<std::uint8_t> &buffer, std::size_t &frame_size)
{
  constexpr std::array<std::uint8_t, 4> magic{'M', 'L', 'I', 'O'};
  const auto position = std::search(buffer.begin(), buffer.end(), magic.begin(), magic.end());
  if(position == buffer.end())
  {
    const auto retain = std::min(buffer.size(), magic.size() - 1U);
    buffer.erase(buffer.begin(), buffer.end() - static_cast<std::ptrdiff_t>(retain));
    return FrameStatus::incomplete;
  }
  buffer.erase(buffer.begin(), position);
  if(buffer.size() < header_size)
    return FrameStatus::incomplete;
  const auto size = static_cast<std::size_t>(buffer[6]) | (static_cast<std::size_t>(buffer[7]) << 8U);
  const auto type = buffer[5];
  const bool valid_size = (type == 1U && size == 28U) ||
                          (type == 2U && size == 14842U) ||
                          (type == 3U && size == 18144U) ||
                          (type == response_type && (size == 3U || size == 3U + calibration_size));
  if(buffer[4] != 2U || !valid_size)
  {
    buffer.erase(buffer.begin());
    return FrameStatus::invalid;
  }
  frame_size = header_size + size + crc_size;
  if(buffer.size() < frame_size)
    return FrameStatus::incomplete;
  if(crc32(buffer.data(), frame_size - crc_size) != read_u32(buffer.data() + frame_size - crc_size))
  {
    buffer.erase(buffer.begin());
    return FrameStatus::invalid;
  }
  return FrameStatus::ready;
}
}

#endif
