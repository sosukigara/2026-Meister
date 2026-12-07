#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <mutex>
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

/// Keep broken libserial ports alive until exit; ~SerialPort() throws in noexcept destructor on hangup.
void QuarantineImuLink(std::shared_ptr<SerialIo> broken) {
  if (!broken) {
    return;
  }
  static auto* links = new std::vector<std::shared_ptr<SerialIo>>();
  static auto* mutex = new std::mutex();
  std::lock_guard<std::mutex> lock(*mutex);
  links->push_back(std::move(broken));
}

class ImuBridgeNode final : public rclcpp::Node {
 public:
  ImuBridgeNode() : Node(kNodeName) {
    port_ = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud", 115200);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link");
    topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(topic_, 10);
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
  void RxLoop() {
    std::shared_ptr<SerialIo> link;
    M5ImuStreamParser parser;
    std::vector<meister_imu::protocol::Sample> samples;
    uint8_t buf[256];

    while (!rx_stop_ && rclcpp::ok()) {
      if (!link) {
        try {
          link = std::shared_ptr<SerialIo>(OpenSerialPort(port_, baud_));
          RCLCPP_INFO(get_logger(), "Opened M5Stack IMU on %s", port_.c_str());
        } catch (const std::exception& e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "M5Stack IMU open failed (%s): %s", port_.c_str(), e.what());
          std::this_thread::sleep_for(std::chrono::seconds(2));
          continue;
        }
      }

      std::size_t n = 0;
      try {
        n = link->Read(buf, sizeof(buf), 50);
      } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "M5Stack IMU read error: %s", e.what());
        QuarantineImuLink(std::move(link));
        parser.Clear();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        continue;
      }

      if (n == 0) {
        continue;
      }
      samples.clear();
      parser.Feed(buf, n, &samples);
      for (const auto& s : samples) {
        if ((s.status & meister_imu::protocol::kImuMissing) != 0) {
          continue;
        }
        sensor_msgs::msg::Imu msg;
        msg.header.stamp = now();
        msg.header.frame_id = frame_id_;
        const ImuYawQuat q = CentiDegYawToQuat(s.yaw_centideg);
        msg.orientation.z = q.z;
        msg.orientation.w = q.w;
        // Yaw-only quaternion (roll/pitch unmeasured -> huge variance so tilt compensation/EKF ignore them).
        msg.orientation_covariance = {1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 0.002};
        msg.angular_velocity.x = CentiDegPerSecToRadPerSec(s.gyro[0]);
        msg.angular_velocity.y = CentiDegPerSecToRadPerSec(s.gyro[1]);
        msg.angular_velocity.z = CentiDegPerSecToRadPerSec(s.gyro[2]);
        msg.angular_velocity_covariance = {0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001};
        msg.linear_acceleration.x = MilliGToMps2(s.accel[0]);
        msg.linear_acceleration.y = MilliGToMps2(s.accel[1]);
        msg.linear_acceleration.z = MilliGToMps2(s.accel[2]);
        msg.linear_acceleration_covariance = {0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};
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

}  // namespace
}  // namespace umeonigiri_serial_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<umeonigiri_serial_bridge::ImuBridgeNode>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
