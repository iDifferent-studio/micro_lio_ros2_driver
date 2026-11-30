#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "serial/serial.h"
#include "std_srvs/srv/set_bool.hpp"

#include "mcu_clock.hpp"

namespace
{
constexpr std::size_t kHeaderSize = 24U;
constexpr std::size_t kImuPayloadSize = 28U;
constexpr std::size_t kRawPayloadSize = 14842U;
constexpr std::size_t kPointCloudPayloadSize = 18144U;
constexpr std::size_t kPointCount = 54U * 42U;
constexpr std::size_t kWirePointSize = 8U;
constexpr std::size_t kRosPointSize = 20U;
constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;

constexpr std::uint8_t kTypeImu = 1U;
constexpr std::uint8_t kTypeRaw = 2U;
constexpr std::uint8_t kTypePointCloud = 3U;

std::uint16_t readU16(const std::vector<std::uint8_t> &data, std::size_t offset)
{
  return static_cast<std::uint16_t>(
    static_cast<std::uint16_t>(data[offset]) |
    (static_cast<std::uint16_t>(data[offset + 1U]) << 8U));
}

std::uint32_t readU32(const std::vector<std::uint8_t> &data, std::size_t offset)
{
  return static_cast<std::uint32_t>(data[offset]) |
         (static_cast<std::uint32_t>(data[offset + 1U]) << 8U) |
         (static_cast<std::uint32_t>(data[offset + 2U]) << 16U) |
         (static_cast<std::uint32_t>(data[offset + 3U]) << 24U);
}

std::int16_t readI16(const std::vector<std::uint8_t> &data, std::size_t offset)
{
  const std::uint16_t value = readU16(data, offset);
  const std::int32_t signed_value = (value <= 0x7FFFU) ?
    static_cast<std::int32_t>(value) : static_cast<std::int32_t>(value) - 0x10000;
  return static_cast<std::int16_t>(signed_value);
}

float readFloat32(const std::vector<std::uint8_t> &data, std::size_t offset)
{
  const std::uint32_t bits = readU32(data, offset);
  float value;
  static_assert(sizeof(value) == sizeof(bits), "Expected 32-bit float");
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void writeFloat32LE(std::vector<std::uint8_t> &data, std::size_t offset, float value)
{
  std::uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  data[offset] = static_cast<std::uint8_t>(bits & 0xFFU);
  data[offset + 1U] = static_cast<std::uint8_t>((bits >> 8U) & 0xFFU);
  data[offset + 2U] = static_cast<std::uint8_t>((bits >> 16U) & 0xFFU);
  data[offset + 3U] = static_cast<std::uint8_t>((bits >> 24U) & 0xFFU);
}

std::size_t expectedPayloadSize(std::uint8_t type)
{
  switch(type)
  {
    case kTypeImu:
      return kImuPayloadSize;
    case kTypeRaw:
      return kRawPayloadSize;
    case kTypePointCloud:
      return kPointCloudPayloadSize;
    default:
      return 0U;
  }
}
}  // namespace

class MicroLioDriver final : public rclcpp::Node
{
public:
  MicroLioDriver()
  : Node("micro_lio_driver")
  {
    port_name_ = declare_parameter<std::string>("port", "/dev/ttyACM0");
    const auto baud_rate = declare_parameter<std::int64_t>("baud_rate", 115200);
    frame_id_ = declare_parameter<std::string>("frame_id", "mlio_laser_link");
    imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", "mlio_imu_link");
    tof_mode_ = declare_parameter<std::string>("tof_mode", "pointcloud");
    const bool diagnostics = declare_parameter<bool>("diagnostics", false);
    if((baud_rate <= 0) || (baud_rate > std::numeric_limits<std::uint32_t>::max()))
    {
      throw std::invalid_argument("baud_rate must be a positive uint32 value");
    }
    if((tof_mode_ != "raw") && (tof_mode_ != "pointcloud"))
    {
      throw std::invalid_argument("tof_mode must be 'raw' or 'pointcloud'");
    }

    baud_rate_ = static_cast<std::uint32_t>(baud_rate);
    auto sensor_qos = rclcpp::SensorDataQoS();
    sensor_qos.reliable();
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      "imu/data", sensor_qos);
    pointcloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "points", sensor_qos);
    mode_service_ = create_service<std_srvs::srv::SetBool>(
      "~/set_tof_mode",
      std::bind(
        &MicroLioDriver::setTofMode, this, std::placeholders::_1, std::placeholders::_2));

    connectSerial();
    timer_ = create_wall_timer(
      std::chrono::milliseconds(2), std::bind(&MicroLioDriver::pollSerial, this));
    if(diagnostics)
    {
      diagnostics_timer_ = create_wall_timer(
        std::chrono::seconds(5), std::bind(&MicroLioDriver::reportDiagnostics, this));
    }

    RCLCPP_INFO(
      get_logger(),
      "Micro LIO driver ready: port=%s baud=%u laser_frame=%s imu_frame=%s mode=%s",
      port_name_.c_str(), baud_rate_, frame_id_.c_str(), imu_frame_id_.c_str(),
      tof_mode_.c_str());
  }

private:
  bool sendModeCommand()
  {
    if((!serial_port_) || (!serial_port_->isOpen()))
    {
      return false;
    }

    const std::uint8_t mode_byte = (tof_mode_ == "raw") ? 0x01U : 0x00U;
    const std::vector<std::uint8_t> command{'M', 'L', 'I', 'O', 0x82U, mode_byte};
    try
    {
      if(serial_port_->write(command) != command.size())
      {
        disconnectSerial();
        return false;
      }
      return true;
    }
    catch(const std::exception &error)
    {
      RCLCPP_WARN(get_logger(), "Failed to write ToF mode command: %s", error.what());
      disconnectSerial();
      return false;
    }
  }

  void connectSerial()
  {
    last_connect_attempt_ = std::chrono::steady_clock::now();
    try
    {
      auto port = std::make_unique<serial::Serial>(
        port_name_, baud_rate_, serial::Timeout::simpleTimeout(0));
      serial_port_ = std::move(port);
      receive_buffer_.clear();
      mcu_clock_.reset();
      if(!sendModeCommand())
      {
        disconnectSerial();
        return;
      }
      RCLCPP_INFO(get_logger(), "Connected to %s", port_name_.c_str());
    }
    catch(const std::exception &error)
    {
      disconnectSerial();
      RCLCPP_WARN(
        get_logger(), "Cannot open %s: %s; retrying", port_name_.c_str(), error.what());
    }
  }

  void disconnectSerial()
  {
    if(serial_port_)
    {
      try
      {
        if(serial_port_->isOpen())
        {
          serial_port_->close();
        }
      }
      catch(const std::exception &error)
      {
        RCLCPP_DEBUG(get_logger(), "Error closing serial port: %s", error.what());
      }
      serial_port_.reset();
    }
    receive_buffer_.clear();
    mcu_clock_.reset();
  }

  void setTofMode(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  {
    const std::string requested_mode = request->data ? "pointcloud" : "raw";
    const std::string previous_mode = tof_mode_;
    tof_mode_ = requested_mode;
    if(!sendModeCommand())
    {
      tof_mode_ = previous_mode;
      response->success = false;
      response->message = "Serial device is disconnected or mode command failed";
      return;
    }

    set_parameter(rclcpp::Parameter("tof_mode", tof_mode_));
    response->success = true;
    response->message = (request->data) ?
      "Pointcloud mode command sent" :
      "Raw ToF mode command sent; raw frames are not published";
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  void pollSerial()
  {
    if((!serial_port_) || (!serial_port_->isOpen()))
    {
      const auto now = std::chrono::steady_clock::now();
      if(now - last_connect_attempt_ >= std::chrono::seconds(1))
      {
        connectSerial();
      }
      return;
    }

    try
    {
      const std::size_t available = serial_port_->available();
      if(available == 0U)
      {
        return;
      }
      const std::size_t read_size = std::min<std::size_t>(available, 4096U);
      std::vector<std::uint8_t> bytes(read_size);
      const std::size_t actual_size = serial_port_->read(bytes.data(), bytes.size());
      bytes.resize(actual_size);
      received_bytes_ += actual_size;
      receive_buffer_.insert(receive_buffer_.end(), bytes.begin(), bytes.end());
    }
    catch(const std::exception &error)
    {
      RCLCPP_WARN(get_logger(), "Serial read failed: %s; reconnecting", error.what());
      disconnectSerial();
      last_connect_attempt_ = std::chrono::steady_clock::now();
      return;
    }
    processReceiveBuffer();
  }

  void processReceiveBuffer()
  {
    constexpr std::array<std::uint8_t, 4> magic{'M', 'L', 'I', 'O'};
    while(true)
    {
      auto magic_position = std::search(
        receive_buffer_.begin(), receive_buffer_.end(), magic.begin(), magic.end());
      if(magic_position == receive_buffer_.end())
      {
        const std::size_t retain = std::min<std::size_t>(receive_buffer_.size(), magic.size() - 1U);
        receive_buffer_.erase(
          receive_buffer_.begin(), receive_buffer_.end() - static_cast<std::ptrdiff_t>(retain));
        return;
      }
      if(magic_position != receive_buffer_.begin())
      {
        receive_buffer_.erase(receive_buffer_.begin(), magic_position);
      }
      if(receive_buffer_.size() < kHeaderSize)
      {
        return;
      }

      const std::uint8_t version = receive_buffer_[4U];
      const std::uint8_t type = receive_buffer_[5U];
      const std::uint16_t payload_size = readU16(receive_buffer_, 6U);
      const std::size_t expected_size = expectedPayloadSize(type);
      if((version != 1U) || (expected_size == 0U) || (payload_size != expected_size))
      {
        ++invalid_headers_;
        receive_buffer_.erase(receive_buffer_.begin());
        continue;
      }

      const std::size_t packet_size = kHeaderSize + payload_size;
      if(receive_buffer_.size() < packet_size)
      {
        return;
      }

      processPacket(type, payload_size);
      receive_buffer_.erase(
        receive_buffer_.begin(),
        receive_buffer_.begin() + static_cast<std::ptrdiff_t>(packet_size));
    }
  }

  void reportDropCounters()
  {
    const std::uint32_t imu_dropped = readU32(receive_buffer_, 16U);
    const std::uint32_t tof_dropped = readU32(receive_buffer_, 20U);
    if((imu_dropped != last_imu_dropped_) || (tof_dropped != last_tof_dropped_))
    {
      RCLCPP_WARN(
        get_logger(), "Firmware drop counters: IMU=%u ToF=%u",
        imu_dropped, tof_dropped);
      last_imu_dropped_ = imu_dropped;
      last_tof_dropped_ = tof_dropped;
    }
  }

  void processPacket(std::uint8_t type, std::uint16_t payload_size)
  {
    reportDropCounters();

    if(get_clock()->ros_time_is_active())
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot map live MCU timestamps while ROS simulated time is active");
      mcu_clock_.reset();
      return;
    }

    const auto host_time = now();
    const auto steady_time = std::chrono::steady_clock::now().time_since_epoch();
    const auto steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(steady_time).count();
    const auto stream = (type == kTypeImu) ? McuClock::Stream::Imu : McuClock::Stream::Tof;
    const auto mapped = mcu_clock_.map(
      stream, readU32(receive_buffer_, 8U), readU32(receive_buffer_, 12U),
      host_time.nanoseconds(), steady_ns);
    if(mapped.status == McuClock::Status::Duplicate ||
       mapped.status == McuClock::Status::TimestampRegression)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Skipping %s packet: %s; if this persists, reconnect or restart the driver",
        type == kTypeImu ? "IMU" : "ToF",
        mapped.status == McuClock::Status::Duplicate ?
        "duplicate sequence" : "MCU timestamp moved backwards");
      return;
    }
    if(mapped.status == McuClock::Status::DeviceReset)
    {
      RCLCPP_WARN(get_logger(), "Packet sequence moved backwards; resetting MCU clock mapping");
    }
    else if(mapped.status == McuClock::Status::HostClockJump)
    {
      RCLCPP_WARN(get_logger(), "Host clock jumped; resetting MCU clock mapping");
    }
    if(mapped.timestamp_ns < 0)
    {
      RCLCPP_ERROR(get_logger(), "Mapped MCU timestamp precedes ROS epoch; dropping packet");
      return;
    }
    const rclcpp::Time stamp(mapped.timestamp_ns, get_clock()->get_clock_type());

    if(type == kTypeImu)
    {
      ++imu_packets_;
      publishImu(stamp);
    }
    else if(type == kTypeRaw)
    {
      ++raw_packets_;
    }
    else if(type == kTypePointCloud)
    {
      ++pointcloud_packets_;
      publishPointCloud(payload_size, stamp);
    }
  }

  void reportDiagnostics()
  {
    RCLCPP_INFO(
      get_logger(),
      "Diagnostics (since start): connected=%s rx_bytes=%llu buffered=%zu "
      "invalid_headers=%llu packets[imu=%llu raw=%llu points=%llu] "
      "published[imu=%llu points=%llu]",
      (serial_port_ && serial_port_->isOpen()) ? "yes" : "no",
      static_cast<unsigned long long>(received_bytes_), receive_buffer_.size(),
      static_cast<unsigned long long>(invalid_headers_),
      static_cast<unsigned long long>(imu_packets_),
      static_cast<unsigned long long>(raw_packets_),
      static_cast<unsigned long long>(pointcloud_packets_),
      static_cast<unsigned long long>(imu_published_),
      static_cast<unsigned long long>(pointcloud_published_));
  }

  void publishImu(const rclcpp::Time &stamp)
  {
    sensor_msgs::msg::Imu message;
    message.header.stamp = stamp;
    message.header.frame_id = imu_frame_id_;

    const std::size_t payload = kHeaderSize;
    for(std::size_t axis = 0U; axis < 3U; ++axis)
    {
      const double acceleration_g = static_cast<double>(readI16(receive_buffer_, payload + axis * 2U)) *
        0.000061;
      const double angular_velocity_dps =
        static_cast<double>(readI16(receive_buffer_, payload + 6U + axis * 2U)) * 0.07;
      const double acceleration = acceleration_g * kGravity;
      const double angular_velocity = angular_velocity_dps * kPi / 180.0;
      if(axis == 0U)
      {
        message.linear_acceleration.x = acceleration;
        message.angular_velocity.x = angular_velocity;
      }
      else if(axis == 1U)
      {
        message.linear_acceleration.y = acceleration;
        message.angular_velocity.y = angular_velocity;
      }
      else
      {
        message.linear_acceleration.z = acceleration;
        message.angular_velocity.z = angular_velocity;
      }
    }

    message.orientation.x = readFloat32(receive_buffer_, payload + 12U);
    message.orientation.y = readFloat32(receive_buffer_, payload + 16U);
    message.orientation.z = readFloat32(receive_buffer_, payload + 20U);
    message.orientation.w = readFloat32(receive_buffer_, payload + 24U);
    const std::array<double, 7> values{
      message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w,
      message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z};
    if(!std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);}) ||
       !std::isfinite(message.angular_velocity.x) ||
       !std::isfinite(message.angular_velocity.y) ||
       !std::isfinite(message.angular_velocity.z))
    {
      RCLCPP_WARN(get_logger(), "Skipping IMU packet containing non-finite values");
      return;
    }
    imu_publisher_->publish(message);
    ++imu_published_;
  }

  void publishPointCloud(std::uint16_t payload_size, const rclcpp::Time &stamp)
  {
    if(payload_size != kPointCloudPayloadSize)
    {
      return;
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = frame_id_;
    cloud.height = 42U;
    cloud.width = 54U;
    cloud.is_bigendian = false;
    cloud.is_dense = false;
    cloud.point_step = static_cast<std::uint32_t>(kRosPointSize);
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.fields.resize(5U);

    auto set_field = [&cloud](std::size_t index, const std::string &name,
        std::uint32_t offset, std::uint8_t datatype)
      {
        cloud.fields[index].name = name;
        cloud.fields[index].offset = offset;
        cloud.fields[index].datatype = datatype;
        cloud.fields[index].count = 1U;
      };
    set_field(0U, "x", 0U, sensor_msgs::msg::PointField::FLOAT32);
    set_field(1U, "y", 4U, sensor_msgs::msg::PointField::FLOAT32);
    set_field(2U, "z", 8U, sensor_msgs::msg::PointField::FLOAT32);
    set_field(3U, "intensity", 12U, sensor_msgs::msg::PointField::FLOAT32);
    set_field(4U, "amplitude", 16U, sensor_msgs::msg::PointField::UINT16);
    cloud.data.resize(static_cast<std::size_t>(cloud.row_step) * cloud.height);

    for(std::size_t point = 0U; point < kPointCount; ++point)
    {
      const std::size_t source = kHeaderSize + point * kWirePointSize;
      const std::size_t destination = point * kRosPointSize;
      const std::int16_t x_mm = readI16(receive_buffer_, source);
      const std::int16_t y_mm = readI16(receive_buffer_, source + 2U);
      const std::uint16_t z_mm = readU16(receive_buffer_, source + 4U);
      const std::uint16_t amplitude = readU16(receive_buffer_, source + 6U);
      if(z_mm == 0U)
      {
        const float invalid = std::numeric_limits<float>::quiet_NaN();
        writeFloat32LE(cloud.data, destination, invalid);
        writeFloat32LE(cloud.data, destination + 4U, invalid);
        writeFloat32LE(cloud.data, destination + 8U, invalid);
      }
      else
      {
        writeFloat32LE(cloud.data, destination, static_cast<float>(x_mm) * 0.001F);
        writeFloat32LE(cloud.data, destination + 4U, static_cast<float>(y_mm) * 0.001F);
        writeFloat32LE(cloud.data, destination + 8U, static_cast<float>(z_mm) * 0.001F);
      }
      writeFloat32LE(cloud.data, destination + 12U, static_cast<float>(amplitude));
      cloud.data[destination + 16U] = static_cast<std::uint8_t>(amplitude & 0xFFU);
      cloud.data[destination + 17U] = static_cast<std::uint8_t>((amplitude >> 8U) & 0xFFU);
    }
    pointcloud_publisher_->publish(cloud);
    ++pointcloud_published_;
  }

  std::string port_name_;
  std::string frame_id_;
  std::string imu_frame_id_;
  std::string tof_mode_;
  std::uint32_t baud_rate_{115200U};
  std::unique_ptr<serial::Serial> serial_port_;
  std::vector<std::uint8_t> receive_buffer_;
  McuClock mcu_clock_;
  std::chrono::steady_clock::time_point last_connect_attempt_{};
  std::uint32_t last_imu_dropped_{0U};
  std::uint32_t last_tof_dropped_{0U};
  std::uint64_t received_bytes_{0U};
  std::uint64_t invalid_headers_{0U};
  std::uint64_t imu_packets_{0U};
  std::uint64_t raw_packets_{0U};
  std::uint64_t pointcloud_packets_{0U};
  std::uint64_t imu_published_{0U};
  std::uint64_t pointcloud_published_{0U};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr mode_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<MicroLioDriver>());
  }
  catch(const std::exception &error)
  {
    RCLCPP_FATAL(rclcpp::get_logger("micro_lio_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
