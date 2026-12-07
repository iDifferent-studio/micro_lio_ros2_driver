#include "raw_converter.hpp"

#include "vl53l9_calib_utils.h"

#include <array>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace
{
void check(bool condition, const char *message)
{
  if(!condition)
  {
    throw std::runtime_error(message);
  }
}

void writeFile(const char *path, const std::uint8_t *data, std::size_t size)
{
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file.write(reinterpret_cast<const char *>(data), static_cast<std::streamsize>(size));
  check(static_cast<bool>(file), "Could not write test calibration");
}

void expectInvalid(RawConverter &converter, const char *path)
{
  try
  {
    converter.initialize(path);
  }
  catch(const std::runtime_error &)
  {
    check(!converter.initialized(), "Invalid calibration must not initialize converter");
    return;
  }
  throw std::runtime_error("Invalid calibration was accepted");
}
}

int main()
{
  const char *path = "test_raw_converter_calibration.bin";
  try
  {
    RawConverter converter;
    std::array<std::uint8_t, RAW2PCD_CALIB_SIZE + 1U> calibration{};
    std::array<std::uint8_t, RAW2PCD_FRAME_SIZE> frame{};
    check(converter.convert(frame.data(), frame.size()) == RAW2PCD_NOT_INITIALIZED,
          "Converter accepted raw data without calibration");
    expectInvalid(converter, "missing_test_calibration.bin");
    writeFile(path, calibration.data(), RAW2PCD_CALIB_SIZE - 1U);
    expectInvalid(converter, path);
    writeFile(path, calibration.data(), calibration.size());
    expectInvalid(converter, path);
    writeFile(path, calibration.data(), RAW2PCD_CALIB_SIZE);
    converter.initialize(path);
    check(converter.initialized(), "Valid calibration was rejected");
    try
    {
      converter.initialize(calibration.data(), RAW2PCD_CALIB_SIZE - 1U);
      throw std::logic_error("Truncated device calibration accepted");
    }
    catch(const std::runtime_error &)
    {
      check(!converter.initialized(), "Invalid device calibration must not initialize converter");
    }
    converter.initialize(calibration.data(), RAW2PCD_CALIB_SIZE);
    check(converter.initialized(), "Device calibration was rejected");

    check(converter.convert(frame.data(), frame.size()) == RAW2PCD_UNSUPPORTED_FRAME,
          "Invalid metadata was accepted");
    vl53l9_metadata_t metadata{};
    metadata.frame_width = RAW2PCD_WIDTH;
    metadata.frame_height = RAW2PCD_HEIGHT;
    metadata.binning = 2U;
    metadata.nb_step = 6U;
    std::memcpy(frame.data() + frame.size() - sizeof(metadata), &metadata, sizeof(metadata));
    frame[2U] = 0xE8U;
    frame[3U] = 0x03U;
    frame[RAW2PCD_POINTS * 2U + 2U] = 0x34U;
    frame[RAW2PCD_POINTS * 2U + 3U] = 0x12U;
    check(converter.convert(frame.data(), frame.size()) == RAW2PCD_OK, "Raw conversion failed");
    const auto &points = converter.points();
    check(points[4U] == 0U && points[5U] == 0U, "Zero distance must be invalid");
    check(points[RAW2PCD_POINT_SIZE + 4U] != 0U || points[RAW2PCD_POINT_SIZE + 5U] != 0U,
          "Nonzero distance did not produce a valid point");
    check(points[RAW2PCD_POINT_SIZE + 6U] == 0x34U &&
          points[RAW2PCD_POINT_SIZE + 7U] == 0x12U, "Amplitude was not preserved");
    const auto original_z = static_cast<std::uint16_t>(
      points[RAW2PCD_POINT_SIZE + 4U] | (points[RAW2PCD_POINT_SIZE + 5U] << 8U));
    calibration[0x120U] = 100U;
    writeFile(path, calibration.data(), RAW2PCD_CALIB_SIZE);
    converter.initialize(path);
    check(converter.convert(frame.data(), frame.size()) == RAW2PCD_OK, "Calibrated conversion failed");
    const auto calibrated_z = static_cast<std::uint16_t>(
      points[RAW2PCD_POINT_SIZE + 4U] | (points[RAW2PCD_POINT_SIZE + 5U] << 8U));
    check(calibrated_z != original_z, "Calibration offset did not affect the output");
    check(converter.convert(frame.data(), frame.size() - 1U) == RAW2PCD_INVALID_ARGUMENT,
          "Truncated frame was accepted");
    std::remove(path);
    std::cout << "Raw converter tests passed\n";
    return 0;
  }
  catch(const std::exception &error)
  {
    std::remove(path);
    std::cerr << error.what() << '\n';
    return 1;
  }
}
