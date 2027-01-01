#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "umeonigiri_serial_bridge/m5stack_imu_parser.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace umeonigiri_serial_bridge {
namespace {

constexpr char kNodeName[] = "umeonigiri_imu_bridge";

}  // namespace

class ImuBridgeNode final : public rclcpp::Node {
 public:
  explicit ImuBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : Node(kNodeName, options) {
    port_ = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud", 115200);
    if (baud_ <= 0) {
      throw std::invalid_argument("baud must be positive");
    }
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link");
    topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(topic_, rclcpp::SensorDataQoS());
    rx_stop_ = false;
    rx_thread_ = std::thread([this] { RxLoop(); });

    RCLCPP_INFO(get_logger(), "M5Stack IMU bridge ready (port=%s baud=%d topic=%s)",
                port_.c_str(), baud_, topic_.c_str());
  }

  ~ImuBridgeNode() override {
    rx_stop_ = true;
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
  }

 private:
  void SleepInterruptibleMs(int total_ms) const {
    for (int elapsed = 0; elapsed < total_ms && !rx_stop_ && rclcpp::ok(); elapsed += 50) {
      std::this_thread::sleep_for(std::chrono::milliseconds(std::min(50, total_ms - elapsed)));
    }
  }

  void RxLoop() {
    std::shared_ptr<SerialIo> link;
    M5ImuStreamParser parser;
    std::vector<meister_imu::protocol::Sample> samples;
    uint8_t buf[256];

    sensor_msgs::msg::Imu msg;
    msg.header.frame_id = frame_id_;
    // Yaw-only quaternion (roll/pitch unmeasured -> huge variance so tilt compensation/EKF ignore them).
    msg.orientation_covariance = {1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.002};
    msg.angular_velocity_covariance = {0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001};
    msg.linear_acceleration_covariance = {0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};

    using Clock = std::chrono::steady_clock;
    constexpr auto kReconnectTimeout = std::chrono::milliseconds(2000);
    Clock::time_point last_rx = Clock::now();
    Clock::time_point last_frame = Clock::now();

    while (!rx_stop_ && rclcpp::ok()) {
      if (!link) {
        try {
          link = std::shared_ptr<SerialIo>(OpenSerialPort(port_, baud_, /*control_modem_lines=*/false));
          parser.Clear();
          last_rx = Clock::now();
          last_frame = last_rx;
          RCLCPP_INFO(get_logger(), "Opened M5Stack IMU on %s", port_.c_str());
        } catch (const std::exception& e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "M5Stack IMU open failed (%s): %s", port_.c_str(), e.what());
          SleepInterruptibleMs(2000);
          continue;
        }
      }

      std::size_t n = 0;
      try {
        n = link->Read(buf, sizeof(buf), 50);
      } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "M5Stack IMU read error: %s", e.what());
        link.reset();
        parser.Clear();
        SleepInterruptibleMs(500);
        continue;
      }

      const auto rx_now = Clock::now();
      if (n > 0) {
        last_rx = rx_now;
      } else if (rx_now - last_rx >= kReconnectTimeout) {
        // Port stays open after USB-CDC re-enumeration on some hosts; reopen to recover frames.
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "M5Stack IMU no data for %lld ms on %s; reopening link",
                             static_cast<long long>(
                                 std::chrono::duration_cast<std::chrono::milliseconds>(
                                     rx_now - last_rx).count()),
                             port_.c_str());
        link.reset();
        parser.Clear();
        SleepInterruptibleMs(200);
        continue;
      }

      if (n == 0) {
        continue;
      }
      samples.clear();
      parser.Feed(buf, n, &samples);
      if (!samples.empty()) {
        last_frame = rx_now;
      } else if (rx_now - last_frame >= kReconnectTimeout) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "M5Stack IMU bytes received but no valid frames for %lld ms; reopening link",
                             static_cast<long long>(
                                 std::chrono::duration_cast<std::chrono::milliseconds>(
                                     rx_now - last_frame).count()));
        link.reset();
        parser.Clear();
        SleepInterruptibleMs(200);
        continue;
      }
      for (const auto& s : samples) {
        if ((s.status & meister_imu::protocol::kImuMissing) != 0) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "M5Stack IMU firmware reports IMU missing/calibrating");
          continue;
        }
        const bool clamped = (s.status & meister_imu::protocol::kClamped) != 0;
        if (clamped) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "M5Stack IMU sample clamped (rate/accel exceeded fixed-point range)");
        }
        msg.header.stamp = now();
        const ImuYawQuat q = CentiDegYawToQuat(s.yaw_centideg);
        msg.orientation.z = q.z;
        msg.orientation.w = q.w;
        msg.angular_velocity.x = CentiDegPerSecToRadPerSec(s.gyro[0]);
        msg.angular_velocity.y = CentiDegPerSecToRadPerSec(s.gyro[1]);
        msg.angular_velocity.z = CentiDegPerSecToRadPerSec(s.gyro[2]);
        msg.linear_acceleration.x = MilliGToMps2(s.accel[0]);
        msg.linear_acceleration.y = MilliGToMps2(s.accel[1]);
        msg.linear_acceleration.z = MilliGToMps2(s.accel[2]);
        const double yaw_cov = clamped ? 1e3 : 0.002;
        const double gyro_cov = clamped ? 1e3 : 0.002;
        const double accel_cov = clamped ? 1e3 : 0.05;
        msg.orientation_covariance[8] = yaw_cov;
        msg.angular_velocity_covariance[0] = gyro_cov;
        msg.angular_velocity_covariance[4] = gyro_cov;
        msg.angular_velocity_covariance[8] = gyro_cov;
        msg.linear_acceleration_covariance[0] = accel_cov;
        msg.linear_acceleration_covariance[4] = accel_cov;
        msg.linear_acceleration_covariance[8] = accel_cov;
        imu_pub_->publish(msg);
      }
    }
  }

  std::string port_;
  int baud_ = 115200;
  std::string frame_id_ = "imu_link";
  std::string topic_ = "/imu/data";
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  std::atomic<bool> rx_stop_{false};
  std::thread rx_thread_;
};

}  // namespace umeonigiri_serial_bridge

#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(umeonigiri_serial_bridge::ImuBridgeNode)
#else
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<umeonigiri_serial_bridge::ImuBridgeNode> node;
  try {
    node = std::make_shared<umeonigiri_serial_bridge::ImuBridgeNode>();
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger(umeonigiri_serial_bridge::kNodeName), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
#endif
