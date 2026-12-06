#include "raw_converter.hpp"

#include <fstream>
#include <array>
#include <cstring>
#include <stdexcept>

void RawConverter::initialize(const std::string &calibration_path)
{
  initialized_ = false;
  std::ifstream file(calibration_path, std::ios::binary);
  if(!file)
  {
    throw std::runtime_error("Cannot open calibration file: " + calibration_path);
  }
  std::array<std::uint8_t, RAW2PCD_CALIB_SIZE> data{};
  file.read(reinterpret_cast<char *>(data.data()), data.size());
  if(file.gcount() != RAW2PCD_CALIB_SIZE || file.bad())
  {
    throw std::runtime_error("Calibration file must contain exactly 2332 bytes: " + calibration_path);
  }
  if(file.peek() != std::char_traits<char>::eof() || file.bad())
  {
    throw std::runtime_error("Calibration file must contain exactly 2332 bytes: " + calibration_path);
  }
  initialize(data.data(), data.size());
}

void RawConverter::initialize(const std::uint8_t *data, std::size_t size)
{
  initialized_ = false;
  const std::uint16_t endian_check = 1U;
  if(*reinterpret_cast<const std::uint8_t *>(&endian_check) != 1U)
    throw std::runtime_error("raw2pcd requires a little-endian host");
  if(data == nullptr || size != RAW2PCD_CALIB_SIZE)
    throw std::runtime_error("Calibration must contain exactly 2332 bytes");
  std::memcpy(calibration_.data(), data, size);
  const auto status = raw2pcd_init(
    reinterpret_cast<std::uint8_t *>(calibration_.data()), RAW2PCD_CALIB_SIZE);
  if(status != RAW2PCD_OK)
  {
    throw std::runtime_error("raw2pcd initialization failed: " + std::to_string(status));
  }
  initialized_ = true;
}

raw2pcd_status_t RawConverter::convert(const std::uint8_t *frame, std::size_t size)
{
  if(!initialized_)
  {
    return RAW2PCD_NOT_INITIALIZED;
  }
  return raw2pcd_convert(frame, size, points_.data(), points_.size());
}
