#ifndef MICRO_LIO_ROSPKG_MCU_CLOCK_HPP_
#define MICRO_LIO_ROSPKG_MCU_CLOCK_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

class McuClock
{
public:
  enum class Stream : std::size_t { Imu, Tof };
  enum class Status { Ok, Initialized, DeviceReset, HostClockJump, ClockGap, Duplicate, TimestampRegression };

  struct Result
  {
    Status status;
    std::int64_t timestamp_ns;
  };

  void reset()
  {
    initialized_ = false;
    streams_ = {};
  }

  Result map(Stream stream, std::uint32_t sequence, std::uint32_t tick,
             std::int64_t host_ns, std::int64_t steady_ns)
  {
    Status status = Status::Ok;
    if(initialized_ && (steady_ns < latest_steady_ns_ ||
       steady_ns - latest_steady_ns_ >= kHalfWrapNs))
    {
      reset();
      status = Status::ClockGap;
    }
    if(initialized_)
    {
      auto &previous = streams_[static_cast<std::size_t>(stream)];
      if(previous.valid && (steady_ns < previous.steady_ns ||
         steady_ns - previous.steady_ns >= kHalfWrapNs))
        previous.valid = false;
      if(previous.valid)
      {
        const std::int64_t seq_delta = modularDelta(sequence, previous.sequence);
        if(seq_delta == 0)
        {
          return {Status::Duplicate, 0};
        }
        if(seq_delta < 0)
        {
          reset();
          status = Status::DeviceReset;
        }
        else if(modularDelta(tick, previous.tick) < 0)
        {
          return {Status::TimestampRegression, 0};
        }
      }

      if(initialized_)
      {
        const std::int64_t host_elapsed = host_ns - host_anchor_ns_;
        const std::int64_t steady_elapsed = steady_ns - steady_anchor_ns_;
        const std::int64_t difference = host_elapsed - steady_elapsed;
        if(difference > kHostJumpThresholdNs || difference < -kHostJumpThresholdNs)
        {
          reset();
          status = Status::HostClockJump;
        }
      }
    }

    if(!initialized_)
    {
      initialized_ = true;
      latest_tick_ = tick;
      latest_extended_us_ = static_cast<std::int64_t>(tick);
      anchor_extended_us_ = latest_extended_us_;
      host_anchor_ns_ = host_ns;
      steady_anchor_ns_ = steady_ns;
      if(status == Status::Ok)
      {
        status = Status::Initialized;
      }
    }

    const std::int64_t delta = modularDelta(tick, latest_tick_);
    const std::int64_t extended_us = latest_extended_us_ + delta;
    if(delta > 0)
    {
      latest_tick_ = tick;
      latest_extended_us_ = extended_us;
    }
    latest_steady_ns_ = steady_ns;
    streams_[static_cast<std::size_t>(stream)] = {true, sequence, tick, steady_ns};
    return {status, host_anchor_ns_ + (extended_us - anchor_extended_us_) * 1000LL};
  }

private:
  static std::int64_t modularDelta(std::uint32_t value, std::uint32_t reference)
  {
    const std::uint32_t delta = value - reference;
    return (delta <= 0x7fffffffU) ? static_cast<std::int64_t>(delta) :
           static_cast<std::int64_t>(delta) - 0x100000000LL;
  }

  struct StreamState
  {
    bool valid = false;
    std::uint32_t sequence = 0;
    std::uint32_t tick = 0;
    std::int64_t steady_ns = 0;
  };

  static constexpr std::int64_t kHostJumpThresholdNs = 1000000000LL;
  static constexpr std::int64_t kHalfWrapNs = 0x80000000LL * 1000LL;
  bool initialized_ = false;
  std::array<StreamState, 2> streams_{};
  std::uint32_t latest_tick_ = 0;
  std::int64_t latest_extended_us_ = 0;
  std::int64_t anchor_extended_us_ = 0;
  std::int64_t latest_steady_ns_ = 0;
  std::int64_t host_anchor_ns_ = 0;
  std::int64_t steady_anchor_ns_ = 0;
};

#endif
