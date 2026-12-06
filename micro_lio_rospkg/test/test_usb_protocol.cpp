#include "usb_protocol.hpp"

#include <cassert>
#include <iostream>

static void append_crc(std::vector<std::uint8_t> &packet)
{
  auto crc = usb_protocol::crc32(packet.data(), packet.size());
  for(unsigned shift = 0; shift < 32; shift += 8)
    packet.push_back(static_cast<std::uint8_t>(crc >> shift));
}

int main()
{
  const std::vector<std::uint8_t> start{'M','L','I','O',2,0xa0,0x79,0x11,0x3d,0xe6};
  const std::vector<std::uint8_t> stop{'M','L','I','O',2,0xa1,0xef,0x21,0x3a,0x91};
  const std::vector<std::uint8_t> calibration{'M','L','I','O',2,0x83,1,0xf3,0x5c,0x93,0x32};
  assert(usb_protocol::command(0xa0) == start);
  assert(usb_protocol::command(0xa1) == stop);
  assert(usb_protocol::command(0x83, 1) == calibration);
  const std::vector<std::uint8_t> mode{'M','L','I','O',2,0x82,0,0x24,0x5d,0x8f,0x5c};
  assert(usb_protocol::command(0x82, 0) == mode);
  std::vector<std::uint8_t> actual_response{
    0x4d,0x4c,0x49,0x4f,0x02,0x04,0x03,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0xcb,0xf9,0x02,0x00,0x4e,0x5f,0x00,0x00,0x82,0x00,0x01,0xc0,0x47,0xc1,0xcf};
  std::size_t size = 0;
  assert(usb_protocol::next_frame(actual_response, size) == usb_protocol::FrameStatus::ready);
  assert(size == actual_response.size());
  std::vector<std::uint8_t> stop_response(27U, 0U);
  stop_response[0] = 'M'; stop_response[1] = 'L'; stop_response[2] = 'I'; stop_response[3] = 'O';
  stop_response[4] = 2; stop_response[5] = 4; stop_response[6] = 3;
  stop_response[24] = 0xa1;
  append_crc(stop_response);
  std::vector<std::uint8_t> partial(stop_response.begin(), stop_response.begin() + 26);
  assert(usb_protocol::next_frame(partial, size) == usb_protocol::FrameStatus::incomplete);
  partial.insert(partial.end(), stop_response.begin() + 26, stop_response.end());
  assert(usb_protocol::next_frame(partial, size) == usb_protocol::FrameStatus::ready);
  assert(size == 31U && partial[24] == 0xa1 && partial[25] == 0 && partial[26] == 0);
  std::vector<std::uint8_t> packet(24U + 3U + usb_protocol::calibration_size, 0U);
  packet[0] = 'M'; packet[1] = 'L'; packet[2] = 'I'; packet[3] = 'O';
  packet[4] = 2; packet[5] = 4;
  const std::size_t length = packet.size() - 24U;
  packet[6] = static_cast<std::uint8_t>(length);
  packet[7] = static_cast<std::uint8_t>(length >> 8U);
  packet[24] = 0x83; packet[26] = 1;
  append_crc(packet);
  std::vector<std::uint8_t> input(packet.begin(), packet.begin() + 100);
  size = 0;
  assert(usb_protocol::next_frame(input, size) == usb_protocol::FrameStatus::incomplete);
  input.insert(input.end(), packet.begin() + 100, packet.end());
  input.insert(input.end(), packet.begin(), packet.end());
  assert(usb_protocol::next_frame(input, size) == usb_protocol::FrameStatus::ready);
  assert(size == 2363U);
  input.erase(input.begin(), input.begin() + static_cast<std::ptrdiff_t>(size));
  assert(usb_protocol::next_frame(input, size) == usb_protocol::FrameStatus::ready);
  input[27] ^= 1U;
  input.insert(input.end(), packet.begin(), packet.end());
  assert(usb_protocol::next_frame(input, size) == usb_protocol::FrameStatus::invalid);
  assert(usb_protocol::next_frame(input, size) == usb_protocol::FrameStatus::ready);
  assert(input.size() == packet.size());
  std::cout << "USB protocol tests passed\n";
}
