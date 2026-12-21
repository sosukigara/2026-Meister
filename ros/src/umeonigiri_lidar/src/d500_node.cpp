// SPDX-License-Identifier: MIT
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "umeonigiri_lidar/d500_protocol.hpp"
#include "umeonigiri_lidar/scan_processor.hpp"

namespace
{

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

}  // namespace

class D500Node : public rclcpp::Node
{
public:
  explicit D500Node(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
  : Node("d500_node", options)
  {
    port_ = this->declare_parameter<std::string>("port", "/dev/ttyUSB1");
    baudrate_ = this->declare_parameter<int>("baudrate", 230400);
    frame_id_ = this->declare_parameter<std::string>("frame_id", "lidar_link");
    topic_name_ = this->declare_parameter<std::string>("topic_name", "/scan");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom");
    imu_topic_ = this->declare_parameter<std::string>("imu_topic", "/imu/data");

    range_min_ = this->declare_parameter<double>("range_min", 0.12);
    range_max_ = this->declare_parameter<double>("range_max", 12.0);
    scan_frequency_ = this->declare_parameter<double>("scan_frequency", 10.0);

    clockwise_ = this->declare_parameter<bool>("clockwise", true);
    angle_offset_deg_ = this->declare_parameter<double>("angle_offset_deg", 0.0);
    bins_ = this->declare_parameter<int>("bins", 720);

    filter_cfg_.speckle_filter_enabled =
      this->declare_parameter<bool>("speckle_filter_enabled", true);
    filter_cfg_.speckle_max_neighbor_diff_m = static_cast<float>(
      this->declare_parameter<double>("speckle_max_neighbor_diff", 0.25));
    filter_cfg_.deskew_enabled =
      this->declare_parameter<bool>("deskew_enabled", true);
    filter_cfg_.deskew_min_wz_rad_s =
      this->declare_parameter<double>("deskew_min_wz", 0.05);
    filter_cfg_.deskew_min_vx_mps =
      this->declare_parameter<double>("deskew_min_vx", 0.02);
    filter_cfg_.deskew_sign =
      this->declare_parameter<double>("deskew_sign", 1.0);
    filter_cfg_.min_intensity =
      this->declare_parameter<int>("min_intensity", 15);
    filter_cfg_.tilt_compensation_enabled =
      this->declare_parameter<bool>("tilt_compensation_enabled", false);
    filter_cfg_.max_tilt_rad =
      this->declare_parameter<double>("max_tilt_rad", 0.25);
    lidar_offset_x_ = this->declare_parameter<double>("lidar_offset_x", -0.0577);
    lidar_offset_y_ = this->declare_parameter<double>("lidar_offset_y", 0.0);
    if (!std::isfinite(lidar_offset_x_)) {
      lidar_offset_x_ = 0.0;
    }
    if (!std::isfinite(lidar_offset_y_)) {
      lidar_offset_y_ = 0.0;
    }
    // Optional chassis self-occlusion box mask in lidar frame (CAD defaults around offset x=-0.0577).
    mask_box_enabled_ = this->declare_parameter<bool>("mask_box_enabled", false);
    mask_box_min_x_ = this->declare_parameter<double>("mask_box_min_x", -0.336);
    mask_box_max_x_ = this->declare_parameter<double>("mask_box_max_x", 0.452);
    mask_box_min_y_ = this->declare_parameter<double>("mask_box_min_y", -0.224);
    mask_box_max_y_ = this->declare_parameter<double>("mask_box_max_y", 0.224);
    if (!std::isfinite(mask_box_min_x_) || !std::isfinite(mask_box_max_x_) ||
        !std::isfinite(mask_box_min_y_) || !std::isfinite(mask_box_max_y_) ||
        mask_box_min_x_ >= mask_box_max_x_ || mask_box_min_y_ >= mask_box_max_y_) {
      mask_box_enabled_ = false;
    }
    filter_cfg_ = umeonigiri_lidar::SanitizeScanFilterConfig(filter_cfg_);

    if (bins_ < 90 || bins_ > 7200) {
      RCLCPP_WARN(this->get_logger(), "Invalid bins=%d; falling back to 360", bins_);
      bins_ = 360;
    }
    if (!std::isfinite(scan_frequency_) || scan_frequency_ <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "Invalid scan_frequency=%.3f; falling back to 10.0 Hz", scan_frequency_);
      scan_frequency_ = 10.0;
    } else {
      scan_frequency_ = std::clamp(scan_frequency_, 0.5, 100.0);
    }
    if (!std::isfinite(range_min_) || range_min_ < 0.0) {
      range_min_ = 0.12;
    }
    if (!std::isfinite(range_max_) || range_max_ <= range_min_) {
      range_max_ = std::max(12.0, range_min_ + 1.0);
    }
    if (!std::isfinite(angle_offset_deg_)) {
      angle_offset_deg_ = 0.0;
    }

    angle_increment_ = (2.0 * M_PI) / static_cast<double>(bins_);

    ranges_.assign(bins_, std::numeric_limits<float>::infinity());
    intensities_.assign(bins_, 0.0f);
    speckle_scratch_.resize(bins_);
    rx_buffer_.reserve(4096);

    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(topic_name_, 10);

    if (!openSerial()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Failed to open serial port %s at startup; RX thread will retry periodically",
        port_.c_str());
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "LDLiDAR D500 decoder started on %s at %d baud (speckle=%s deskew=se2:%s min_int=%d range_min=%.2fm)",
        port_.c_str(),
        baudrate_,
        filter_cfg_.speckle_filter_enabled ? "on" : "off",
        filter_cfg_.deskew_enabled ? "on" : "off",
        filter_cfg_.min_intensity,
        range_min_
      );
    }

    // Only subscribe to high-rate /odom and /imu while LiDAR serial is connected so
    // an unplugged LiDAR does not wake this node 50 times/sec doing nothing.
    syncSubscriptions();
    sub_sync_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), [this] { syncSubscriptions(); });

    // Use a blocking poll() RX thread instead of 500 Hz timer polling; also handles reconnects.
    rx_stop_.store(false, std::memory_order_release);
    rx_thread_ = std::thread([this] { pollLoop(); });
  }

  ~D500Node()
  {
    {
      std::lock_guard<std::mutex> lock(rx_stop_mutex_);
      rx_stop_.store(true, std::memory_order_release);
    }
    rx_stop_cv_.notify_all();
    if (rx_thread_.joinable()) {
      rx_thread_.join();
    }
    if (serial_fd_ >= 0) {
      close(serial_fd_);
      serial_fd_ = -1;
    }
  }

private:
  std::pair<double, double> activeOdomVelocity() const
  {
    if (!filter_cfg_.deskew_enabled) {
      return {0.0, 0.0};
    }
    double vx = 0.0;
    double wz = 0.0;
    int64_t stamp_ns = 0;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      vx = latest_vx_;
      wz = latest_wz_;
      stamp_ns = latest_odom_ns_;
    }
    if (stamp_ns <= 0) {
      return {0.0, 0.0};
    }
    const int64_t age_ns = this->now().nanoseconds() - stamp_ns;
    if (age_ns < 0 || age_ns > 300000000LL) {
      return {0.0, 0.0};
    }
    return {vx, wz};
  }

  std::pair<double, double> latestImuRollPitch() const
  {
    double roll = 0.0;
    double pitch = 0.0;
    int64_t stamp_ns = 0;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      roll = latest_roll_;
      pitch = latest_pitch_;
      stamp_ns = latest_imu_ns_;
    }
    if (stamp_ns <= 0) {
      return {0.0, 0.0};
    }
    const int64_t age_ns = this->now().nanoseconds() - stamp_ns;
    if (age_ns < 0 || age_ns > 300000000LL) {
      return {0.0, 0.0};
    }
    return {roll, pitch};
  }

  static speed_t toTermiosBaud(int baud, bool& supported) noexcept
  {
    supported = true;
    switch (baud) {
      case 115200: return B115200;
      case 230400: return B230400;
      case 460800: return B460800;
      case 921600: return B921600;
      default:
        supported = false;
        return B230400;
    }
  }

  void syncSubscriptions()
  {
    const bool connected = serial_connected_.load(std::memory_order_acquire);
    if (connected) {
      if (filter_cfg_.tilt_compensation_enabled && !imu_topic_.empty() && !imu_sub_) {
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
          imu_topic_, rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
            // Skip yaw-only IMUs (e.g. M5Stack Tab5 with roll/pitch variance = 1e6) so
            // tilt projection does not run useless per-point trig on zero roll/pitch.
            if (msg->orientation_covariance[0] < 0.0 ||
                msg->orientation_covariance[0] > 100.0 ||
                msg->orientation_covariance[4] < 0.0 ||
                msg->orientation_covariance[4] > 100.0) {
              return;
            }
            const auto & q = msg->orientation;
            if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
                !std::isfinite(q.z) || !std::isfinite(q.w)) {
              return;
            }
            const double norm_sq = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (norm_sq < 1e-12) {
              return;
            }
            const double inv_norm = 1.0 / std::sqrt(norm_sq);
            const double qx = q.x * inv_norm;
            const double qy = q.y * inv_norm;
            const double qz = q.z * inv_norm;
            const double qw = q.w * inv_norm;
            const double sinr = 2.0 * (qw * qx + qy * qz);
            const double cosr = 1.0 - 2.0 * (qx * qx + qy * qy);
            const double sinp = std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
            const double roll = std::atan2(sinr, cosr);
            const double pitch = std::asin(sinp);
            if (!std::isfinite(roll) || !std::isfinite(pitch)) {
              return;
            }
            const rclcpp::Time now_t = this->now();
            const int64_t stamp_ns =
              (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0)
                ? rclcpp::Time(msg->header.stamp, now_t.get_clock_type()).nanoseconds()
                : now_t.nanoseconds();
            std::lock_guard<std::mutex> lock(imu_mutex_);
            latest_roll_ = roll;
            latest_pitch_ = pitch;
            latest_imu_ns_ = stamp_ns;
          });
      }
      if (filter_cfg_.deskew_enabled && !odom_topic_.empty() && !odom_sub_) {
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
          odom_topic_, rclcpp::SensorDataQoS(),
          [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
            const double vx = msg->twist.twist.linear.x;
            const double wz = msg->twist.twist.angular.z;
            if (!std::isfinite(vx) || !std::isfinite(wz)) {
              return;
            }
            const rclcpp::Time now_t = this->now();
            const int64_t stamp_ns =
              (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0)
                ? rclcpp::Time(msg->header.stamp, now_t.get_clock_type()).nanoseconds()
                : now_t.nanoseconds();
            std::lock_guard<std::mutex> lock(odom_mutex_);
            latest_vx_ = vx;
            latest_wz_ = wz;
            latest_odom_ns_ = stamp_ns;
          });
      }
    } else {
      imu_sub_.reset();
      odom_sub_.reset();
    }
  }

  void closeSerial() noexcept
  {
    serial_connected_.store(false, std::memory_order_release);
    if (serial_fd_ >= 0) {
      close(serial_fd_);
      serial_fd_ = -1;
    }
    rx_buffer_.clear();
    rx_head_ = 0;
    has_last_angle_ = false;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      latest_odom_ns_ = 0;
    }
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      latest_imu_ns_ = 0;
    }
    resetScan();
  }

  bool openSerial()
  {
    if (serial_fd_ >= 0) {
      close(serial_fd_);
      serial_fd_ = -1;
    }
    serial_fd_ = open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);

    if (serial_fd_ < 0) {
      return false;
    }

    termios tty{};

    if (tcgetattr(serial_fd_, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    cfmakeraw(&tty);

    bool baud_supported = true;
    const speed_t speed = toTermiosBaud(baudrate_, baud_supported);
    if (!baud_supported) {
      RCLCPP_WARN(
        this->get_logger(),
        "Unsupported baudrate %d; falling back to 230400.",
        baudrate_
      );
      baudrate_ = 230400;
    }

    if (cfsetispeed(&tty, speed) != 0 || cfsetospeed(&tty, speed) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
      close(serial_fd_);
      serial_fd_ = -1;
      return false;
    }

    tcflush(serial_fd_, TCIFLUSH);
    serial_connected_.store(true, std::memory_order_release);

    return true;
  }

  void interruptibleSleepMs(int total_ms) const
  {
    std::unique_lock<std::mutex> lock(rx_stop_mutex_);
    rx_stop_cv_.wait_for(
      lock, std::chrono::milliseconds(total_ms),
      [this]() { return rx_stop_.load(std::memory_order_acquire) || !rclcpp::ok(); });
  }

  void pollLoop()
  {
    auto last_rx_tp = std::chrono::steady_clock::now();
    constexpr auto kRxStallTimeout = std::chrono::seconds(2);
    while (!rx_stop_.load(std::memory_order_acquire) && rclcpp::ok()) {
      if (serial_fd_ < 0) {
        if (!openSerial()) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Waiting for LiDAR serial port %s...", port_.c_str());
          interruptibleSleepMs(500);
          continue;
        }
        last_rx_tp = std::chrono::steady_clock::now();
        RCLCPP_INFO(this->get_logger(), "Reconnected LiDAR on %s", port_.c_str());
      }

      pollfd pfd{};
      pfd.fd = serial_fd_;
      pfd.events = POLLIN;
      const int ret = poll(&pfd, 1, 50);
      if (ret < 0) {
        if (errno == EINTR) {
          continue;
        }
        RCLCPP_ERROR_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "LiDAR poll() error (errno=%d); closing port", errno);
        closeSerial();
        interruptibleSleepMs(500);
        continue;
      }
      if (ret == 0) {
        if (std::chrono::steady_clock::now() - last_rx_tp >= kRxStallTimeout) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "LiDAR serial RX stall (>2s with no data); reconnecting");
          closeSerial();
          interruptibleSleepMs(500);
        }
        continue;
      }
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "LiDAR serial hangup/error (revents=0x%x); reconnecting",
          static_cast<unsigned>(pfd.revents));
        closeSerial();
        interruptibleSleepMs(500);
        continue;
      }
      if ((pfd.revents & POLLIN) != 0) {
        if (!readLoop()) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "LiDAR serial read error/EOF; reconnecting");
          closeSerial();
          interruptibleSleepMs(500);
        } else {
          last_rx_tp = std::chrono::steady_clock::now();
        }
      }
    }
  }

  bool readLoop()
  {
    if (serial_fd_ < 0) {
      return false;
    }

    uint8_t buffer[1024];
    bool received = false;
    constexpr int kMaxReadsPerPoll = 8;
    for (int reads = 0; reads < kMaxReadsPerPoll && !rx_stop_.load(std::memory_order_acquire); ++reads) {
      const ssize_t n = read(serial_fd_, buffer, sizeof(buffer));
      if (n > 0) {
        umeonigiri_lidar::CompactRxBufferIfNeeded(rx_buffer_, rx_head_);
        constexpr size_t kMaxRxBufferBytes = 65536;
        if (rx_buffer_.size() - rx_head_ + static_cast<size_t>(n) > kMaxRxBufferBytes) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "LiDAR RX buffer overflow (%zu bytes); dropping buffered data",
            rx_buffer_.size() - rx_head_);
          rx_buffer_.clear();
          rx_head_ = 0;
        }
        rx_buffer_.insert(rx_buffer_.end(), buffer, buffer + n);
        received = true;
        if (static_cast<size_t>(n) < sizeof(buffer)) {
          break;
        }
      } else if (n == 0) {
        return false;
      } else {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          break;
        }
        if (errno == EINTR) {
          continue;
        }
        return false;
      }
    }

    if (received) {
      umeonigiri_lidar::ExtractD500Packets(
        rx_buffer_, rx_head_,
        [this](const umeonigiri_lidar::D500Frame & frame) { handleFrame(frame); });
    }
    return true;
  }

  void handleFrame(const umeonigiri_lidar::D500Frame & frame)
  {
    const double scan_time_s =
      umeonigiri_lidar::ComputeScanTimeSec(frame.speed_dps, scan_frequency_);
    const auto [vx, wz] = activeOdomVelocity();
    const double vx_lidar = vx - wz * lidar_offset_y_;
    const double vy_lidar = wz * lidar_offset_x_;
    // Precompute tilt trig once per 12-point packet instead of per point; skip when no
    // valid roll/pitch IMU sample is active (e.g. yaw-only M5Stack IMU).
    umeonigiri_lidar::TiltTransform tilt{};
    bool apply_tilt = false;
    if (filter_cfg_.tilt_compensation_enabled) {
      const auto [roll, pitch] = latestImuRollPitch();
      if (std::fabs(roll) > 1e-4 || std::fabs(pitch) > 1e-4) {
        tilt = umeonigiri_lidar::TiltTransform::FromRollPitch(
          roll, pitch, filter_cfg_.max_tilt_rad);
        apply_tilt = true;
      }
    }

    for (const auto & pt : frame.points) {
      if (has_last_angle_ && umeonigiri_lidar::IsScanWrap(last_point_angle_deg_, pt.angle_deg)) {
        publishScan(frame.speed_dps);
        resetScan();
      }

      // Deskew is referenced to scan end (wrap at 360 deg), so use the absolute scan
      // angle. Using angle relative to the first received point would under-estimate
      // elapsed time for the partial first scan after startup/reconnect.
      const double frac = std::fmod(pt.angle_deg, 360.0) * (1.0 / 360.0);
      addPoint(pt.angle_deg, frac, scan_time_s, vx_lidar, vy_lidar, wz, apply_tilt, tilt, pt.distance_mm, pt.intensity);
      last_point_angle_deg_ = pt.angle_deg;
      has_last_angle_ = true;
    }
  }

  void addPoint(
    double angle_deg,
    double point_fraction,
    double scan_time_s,
    double vx,
    double vy,
    double wz,
    bool apply_tilt,
    const umeonigiri_lidar::TiltTransform & tilt,
    uint16_t distance_mm,
    uint8_t intensity)
  {
    if (distance_mm == 0) {
      return;
    }
    if (filter_cfg_.min_intensity > 0 && static_cast<int>(intensity) < filter_cfg_.min_intensity) {
      return;
    }

    if (clockwise_) {
      angle_deg = 360.0 - angle_deg;
    }

    double final_deg = angle_deg + angle_offset_deg_;
    double range_m = static_cast<double>(distance_mm) * 0.001;
    if (apply_tilt) {
      const double beam_rad = final_deg * kDegToRad;
      double corr_rad = 0.0;
      double corr_range = 0.0;
      tilt.ProjectFullCosSin(range_m, std::cos(beam_rad), std::sin(beam_rad), corr_rad, corr_range);
      if (!std::isfinite(corr_range)) {
        return;
      }
      final_deg = corr_rad * kRadToDeg;
      range_m = corr_range;
    }
    if (filter_cfg_.deskew_enabled) {
      const auto deskewed = umeonigiri_lidar::DeskewPointSE2(
        range_m, final_deg * kDegToRad, point_fraction, scan_time_s, vx, wz,
        filter_cfg_.deskew_min_vx_mps, filter_cfg_.deskew_min_wz_rad_s,
        filter_cfg_.deskew_sign, vy);
      final_deg = deskewed.angle_rad * kRadToDeg;
      range_m = deskewed.range_m;
    }

    if (!std::isfinite(range_m) || !std::isfinite(final_deg) ||
        range_m < range_min_ || range_m > range_max_) {
      return;
    }
    if (mask_box_enabled_) {
      const double rad = final_deg * kDegToRad;
      const double px = range_m * std::cos(rad);
      const double py = range_m * std::sin(rad);
      if (px >= mask_box_min_x_ && px <= mask_box_max_x_ &&
          py >= mask_box_min_y_ && py <= mask_box_max_y_) {
        return;
      }
    }

    const int index = umeonigiri_lidar::ComputeScanBinIndex(final_deg, bins_);
    if (index < 0) {
      return;
    }

    if (!std::isfinite(ranges_[index]) || range_m < ranges_[index]) {
      ranges_[index] = static_cast<float>(range_m);
      intensities_[index] = static_cast<float>(intensity);
    }
  }

  void publishScan(uint16_t speed)
  {
    if (filter_cfg_.speckle_filter_enabled) {
      umeonigiri_lidar::ApplySpeckleFilter(
        ranges_, filter_cfg_.speckle_max_neighbor_diff_m, speckle_scratch_);
      for (size_t i = 0; i < ranges_.size(); ++i) {
        if (!std::isfinite(ranges_[i])) {
          intensities_[i] = 0.0f;
        }
      }
    }

    const rclcpp::Time scan_end_stamp = this->now();
    auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();

    const double scan_time_s = umeonigiri_lidar::ComputeScanTimeSec(speed, scan_frequency_);
    const int64_t scan_time_ns = static_cast<int64_t>(scan_time_s * 1e9);
    // When deskew is enabled, all rays are aligned to scan_end_stamp (time_increment = 0).
    // When deskew is disabled, stamp at scan start so rays are never projected into the future;
    // clamp at epoch 0 to avoid negative rclcpp::Time underflow on early simulation clocks.
    if (filter_cfg_.deskew_enabled) {
      scan->header.stamp = scan_end_stamp;
    } else if (scan_end_stamp.nanoseconds() > scan_time_ns) {
      scan->header.stamp = scan_end_stamp - rclcpp::Duration::from_nanoseconds(scan_time_ns);
    } else {
      scan->header.stamp = rclcpp::Time(0, 0, scan_end_stamp.get_clock_type());
    }
    scan->header.frame_id = frame_id_;

    scan->angle_min = static_cast<float>(-M_PI);
    scan->angle_max = static_cast<float>(-M_PI + angle_increment_ * static_cast<double>(bins_ - 1));
    scan->angle_increment = static_cast<float>(angle_increment_);

    scan->scan_time = static_cast<float>(scan_time_s);
    scan->time_increment =
      (filter_cfg_.deskew_enabled || clockwise_)
        ? 0.0f
        : static_cast<float>(scan_time_s / static_cast<double>(bins_));

    scan->range_min = static_cast<float>(range_min_);
    scan->range_max = static_cast<float>(range_max_);

    scan->ranges = ranges_;
    scan->intensities = intensities_;

    scan_pub_->publish(std::move(scan));

    ++publish_counter_;
    if (publish_counter_ % 50 == 0) {
      RCLCPP_INFO(
        this->get_logger(),
        "Published /scan | speed_raw=%u | bins=%d",
        speed,
        bins_
      );
    }
  }

  void resetScan()
  {
    std::fill(ranges_.begin(), ranges_.end(), std::numeric_limits<float>::infinity());
    std::fill(intensities_.begin(), intensities_.end(), 0.0f);
  }

private:
  std::string port_;
  std::string frame_id_;
  std::string topic_name_;
  std::string odom_topic_;
  std::string imu_topic_;

  int baudrate_;
  int serial_fd_{-1};
  int bins_;
  double angle_increment_{0.0};

  double range_min_;
  double range_max_;
  double scan_frequency_;
  double angle_offset_deg_;
  double lidar_offset_x_{-0.0577};
  double lidar_offset_y_{0.0};
  bool mask_box_enabled_{false};
  double mask_box_min_x_{-0.336};
  double mask_box_max_x_{0.452};
  double mask_box_min_y_{-0.224};
  double mask_box_max_y_{0.224};

  bool clockwise_;
  umeonigiri_lidar::ScanFilterConfig filter_cfg_{};

  mutable std::mutex odom_mutex_;
  double latest_vx_{0.0};
  double latest_wz_{0.0};
  int64_t latest_odom_ns_{0};
  mutable std::mutex imu_mutex_;
  double latest_roll_{0.0};
  double latest_pitch_{0.0};
  int64_t latest_imu_ns_{0};
  std::atomic<bool> rx_stop_{false};
  std::atomic<bool> serial_connected_{false};
  mutable std::mutex rx_stop_mutex_;
  mutable std::condition_variable rx_stop_cv_;
  std::thread rx_thread_;

  bool has_last_angle_{false};
  double last_point_angle_deg_{0.0};
  uint64_t publish_counter_{0};

  size_t rx_head_{0};
  std::vector<uint8_t> rx_buffer_;
  std::vector<float> ranges_;
  std::vector<float> intensities_;
  std::vector<float> speckle_scratch_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr sub_sync_timer_;
};

#ifdef UMEONIGIRI_COMPONENT_ONLY
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(D500Node)
#else
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<D500Node>());
  rclcpp::shutdown();
  return 0;
}
#endif
