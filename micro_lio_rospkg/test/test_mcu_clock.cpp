#include "../src/mcu_clock.hpp"

#include <cstdlib>
#include <iostream>

namespace
{
void check(bool condition, const char *description)
{
  if(!condition)
  {
    std::cerr << "FAIL: " << description << '\n';
    std::exit(EXIT_FAILURE);
  }
}
}  // namespace

int main()
{
  using Stream = McuClock::Stream;
  using Status = McuClock::Status;
  constexpr std::int64_t host = 1700000000000000000LL;
  constexpr std::int64_t ms = 1000000LL;
  constexpr std::int64_t us = 1000LL;

  McuClock clock;
  auto result = clock.map(Stream::Imu, 100, 1000, host, 0);
  check(result.status == Status::Initialized && result.timestamp_ns == host, "first packet anchor");
  result = clock.map(Stream::Imu, 101, 1010, host + 40 * ms, 40 * ms);
  check(result.timestamp_ns == host + 10 * us, "timestamp uses microseconds, not arrival delay");
  result = clock.map(Stream::Tof, 20, 1000, host + 50 * ms, 50 * ms);
  check(result.timestamp_ns == host, "late ToF with same tick uses same stamp");
  result = clock.map(Stream::Tof, 21, 1005, host + 60 * ms, 60 * ms);
  check(result.timestamp_ns == host + 5 * us, "cross-stream out-of-order tick");
  check(clock.map(Stream::Imu, 101, 1010, host + 61 * ms, 61 * ms).status == Status::Duplicate,
    "duplicate sequence rejected");
  check(clock.map(Stream::Imu, 102, 1009, host + 62 * ms, 62 * ms).status == Status::TimestampRegression,
    "per-stream timestamp regression rejected");
  result = clock.map(Stream::Imu, 0, 5, host + 70 * ms, 70 * ms);
  check(result.status == Status::DeviceReset && result.timestamp_ns == host + 70 * ms,
    "sequence reset reanchors both streams");
  result = clock.map(Stream::Tof, 0, 5, host + 80 * ms, 80 * ms);
  check(result.timestamp_ns == host + 70 * ms, "reset shares new anchor across streams");
  result = clock.map(Stream::Imu, 1, 15, host + 3000 * ms, 80 * ms);
  check(result.status == Status::HostClockJump && result.timestamp_ns == host + 3000 * ms,
    "host clock jump reanchors mapping");
  result = clock.map(Stream::Imu, 2, 16, host + 1000 * ms, 90 * ms);
  check(result.status == Status::HostClockJump && result.timestamp_ns == host + 1000 * ms,
    "backwards host clock jump reanchors mapping");
  result = clock.map(Stream::Imu, 3, 16, host + 1010 * ms, 100 * ms);
  check(result.status == Status::Ok && result.timestamp_ns == host + 1000 * ms,
    "multiple samples with equal microsecond ticks retain identical stamps");

  clock.reset();
  result = clock.map(Stream::Imu, 0xffffffffU, 0xfffffff8U, host, 0);
  check(result.status == Status::Initialized, "reconnection resets anchor");
  result = clock.map(Stream::Imu, 0, 2, host + 10 * ms, 10 * ms);
  check(result.status == Status::Ok && result.timestamp_ns == host + 10 * us,
    "sequence and MCU tick wrap");
  result = clock.map(Stream::Tof, 0, 0xfffffff8U, host + 20 * ms, 20 * ms);
  check(result.timestamp_ns == host, "late packet across MCU tick wrap");
  result = clock.map(Stream::Tof, 1, 2, host + 30 * ms, 30 * ms);
  check(result.timestamp_ns == host + 10 * us, "matching tick after wrap");

  clock.reset();
  result = clock.map(Stream::Imu, 1, 0, host, 0);
  result = clock.map(Stream::Imu, 2, 0x80000000U, host + 2147483648LL * us, 2147483648LL * us);
  check(result.status == Status::ClockGap && result.timestamp_ns == host + 2147483648LL * us,
    "half-wrap idle gap reanchors instead of misinterpreting the timestamp");

  std::cout << "MCU clock tests passed\n";
  return EXIT_SUCCESS;
}
