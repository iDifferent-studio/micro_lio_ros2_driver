#ifndef MICRO_LIO_RAW_CONVERTER_HPP
#define MICRO_LIO_RAW_CONVERTER_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

extern "C" {
#include "raw2pcd.h"
}

class RawConverter
{
public:
  void initialize(const std::string &calibration_path);
  void initialize(const std::uint8_t *calibration, std::size_t size);
  bool initialized() const { return initialized_; }
  raw2pcd_status_t convert(const std::uint8_t *frame, std::size_t size);
  const std::array<std::uint8_t, RAW2PCD_OUTPUT_SIZE> &points() const { return points_; }

private:
  bool initialized_{false};
  std::array<std::uint16_t, RAW2PCD_CALIB_SIZE / 2U> calibration_{};
  std::array<std::uint8_t, RAW2PCD_OUTPUT_SIZE> points_{};
};

#endif
