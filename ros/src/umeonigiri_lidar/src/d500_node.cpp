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
#include "umeonigiri_lidar/d500_node_config.hpp"
#include "umeonigiri_lidar/d500_sensor_sync.hpp"
#include "umeonigiri_lidar/d500_serial_transport.hpp"
#include "umeonigiri_lidar/motion_history_buffer.hpp"
#include "umeonigiri_lidar/point_transform.hpp"
#include "umeonigiri_lidar/scan_processor.hpp"

class D500Node : public rclcpp::Node
{
public:
  explicit D500Node(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
  : Node("d500_node", options)
  {
    const auto cfg = umeonigiri_lidar::LoadD500NodeConfig(*this);
    port_ = cfg.port; baudrate_ = cfg.baudrate; frame_id_ = cfg.frame_id;
    topic_name_ = cfg.topic_name; odom_topic_ = cfg.odom_topic; imu_topic_ = cfg.imu_topic;
    range_min_ = cfg.range_min; range_max_ = cfg.range_max; scan_frequency_ = cfg.scan_frequency;
    serial_latency_ms_ = cfg.serial_latency_ms; clockwise_ = cfg.clockwise;
    angle_offset_deg_ = cfg.angle_offset_deg; bins_ = cfg.bins;
    lidar_offset_x_ = cfg.lidar_offset_x; lidar_offset_y_ = cfg.lidar_offset_y;
    mask_box_enabled_ = cfg.mask_box_enabled; mask_box_min_x_ = cfg.mask_box_min_x;
    mask_box_max_x_ = cfg.mask_box_max_x; mask_box_min_y_ = cfg.mask_box_min_y;
    mask_box_max_y_ = cfg.mask_box_max_y; filter_cfg_ = cfg.filter_cfg;
    angle_increment_ = (2.0 * M_PI) / static_cast<double>(bins_);
    ranges_.assign(bins_, std::numeric_limits<float>::infinity());
    intensities_.assign(bins_, 0.0f);
    speckle_scratch_.resize(bins_);
    transformer_ = std::make_unique<umeonigiri_lidar::ScanPointTransformer>(cfg.transform_cfg);
    pending_points_.reserve(static_cast<std::size_t>(bins_) * 2 + 16);
    sensor_sync_ = std::make_unique<umeonigiri_lidar::D500SensorSync>(
      *this, filter_cfg_, imu_topic_, odom_topic_, motion_history_);

    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(topic_name_, 10);

    transport_ = std::make_unique<umeonigiri_lidar::D500SerialTransport>(
      port_, baudrate_,
      [this](const umeonigiri_lidar::D500Frame & frame) { handleFrame(frame); },
      [this]() { OnSerialClosed(); });
    if (!transport_->Open()) {
      RCLCPP_WARN(this->get_logger(),
                  "Failed to open serial port %s at startup; RX thread will retry periodically",
                  port_.c_str());
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "LDLiDAR D500 decoder started on %s at %d baud (speckle=%s deskew=se2:%s min_int=%d range_min=%.2fm)",
        port_.c_str(), baudrate_, filter_cfg_.speckle_filter_enabled ? "on" : "off",
        filter_cfg_.deskew_enabled ? "on" : "off", filter_cfg_.min_intensity, range_min_);
    }
    sensor_sync_->SyncSubscriptions(transport_->connected());
    sub_sync_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      [this] { sensor_sync_->SyncSubscriptions(transport_ && transport_->connected()); });
    transport_->Start();
  }

  ~D500Node()
  {
    // Stop timer/subscription callbacks before tearing down the objects they reference.
    if (sub_sync_timer_) {
      sub_sync_timer_->cancel();
    }
    if (transport_) {
      transport_->Stop();
      transport_->Close();
      transport_.reset();
    }
    if (sensor_sync_) {
      sensor_sync_->ClearLatest();
      sensor_sync_.reset();
    }
    sub_sync_timer_.reset();
  }

  void OnSerialClosed()
  {
    has_last_angle_ = false;
    had_scan_subscriber_ = false;
    if (sensor_sync_) sensor_sync_->ClearLatest();
    motion_history_.Clear();
    resetScan();
  }

private:
  void handleFrame(const umeonigiri_lidar::D500Frame & frame)
  {
    const bool has_subscriber = scan_pub_ && scan_pub_->get_subscription_count() > 0;
    if (!has_subscriber) {
      // No /scan consumer: keep serial draining without paying deskew/speckle cost.
      had_scan_subscriber_ = false;
      return;
    }
    if (!had_scan_subscriber_) {
      // 0 -> 1 subscriber transition: discard partial scan and stale motion history so the
      // first published scan is never deskewed with pre-subscription samples.
      had_scan_subscriber_ = true;
      has_last_angle_ = false;
      pending_points_.clear();
      motion_history_.Clear();
      if (sensor_sync_) sensor_sync_->ClearLatest();
      resetScan();
    }
    // Precompute tilt trig once per 12-point packet instead of per point; skip when no
    // valid roll/pitch IMU sample is active (e.g. yaw-only M5Stack IMU).
    umeonigiri_lidar::TiltTransform tilt{};
    bool apply_tilt = false;
    if (filter_cfg_.tilt_compensation_enabled) {
      const auto [roll, pitch] = sensor_sync_->LatestImuRollPitch();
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
      const auto max_pending = std::max<std::size_t>(static_cast<std::size_t>(bins_) * 4, 4096);
      if (pending_points_.size() >= max_pending) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "LiDAR scan exceeded pending-point limit; discarding partial scan");
        resetScan();
      }
      transformer_->AddPendingPoint(pt.angle_deg, frac, apply_tilt, tilt, pt.distance_mm,
                                    pt.intensity, pending_points_);
      last_point_angle_deg_ = pt.angle_deg;
      has_last_angle_ = true;
    }
  }

  void publishScan(uint16_t speed)
  {
    const double scan_time_s = umeonigiri_lidar::ComputeScanTimeSec(speed, scan_frequency_);
    const rclcpp::Time scan_end_stamp = this->now();
    const int64_t latency_ns = static_cast<int64_t>(serial_latency_ms_ * 1e6);
    const int64_t effective_end_ns =
      umeonigiri_lidar::CompensateLatencyNs(scan_end_stamp.nanoseconds(), latency_ns);
    umeonigiri_lidar::MotionDeskewTable table{};
    if (filter_cfg_.deskew_enabled) {
      motion_history_.BuildDeskewTable(effective_end_ns, scan_time_s, lidar_offset_x_,
                                       lidar_offset_y_, 0.30, table,
                                       filter_cfg_.deskew_min_vx_mps,
                                       filter_cfg_.deskew_min_wz_rad_s,
                                       filter_cfg_.deskew_sign);
    }
    transformer_->ProcessPendingScan(pending_points_, table, ranges_, intensities_);
    transformer_->FinalizeScan(ranges_, intensities_, speckle_scratch_);

    auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();
    const int64_t scan_time_ns = static_cast<int64_t>(scan_time_s * 1e9);
    // When deskew is enabled, all rays are aligned to scan_end_stamp (time_increment = 0).
    // When deskew is disabled, stamp at scan start so rays are never projected into the future;
    // clamp at epoch 0 to avoid negative rclcpp::Time underflow on early simulation clocks.
    if (filter_cfg_.deskew_enabled) {
      scan->header.stamp =
        rclcpp::Time(umeonigiri_lidar::CompensateLatencyNs(scan_end_stamp.nanoseconds(),
                                                           latency_ns),
                     scan_end_stamp.get_clock_type());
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
    scan->time_increment = 0.0f;

    scan->range_min = static_cast<float>(range_min_);
    scan->range_max = static_cast<float>(range_max_);

    scan->ranges = ranges_;
    scan->intensities = intensities_;

    scan_pub_->publish(std::move(scan));

    ++publish_counter_;
    if (publish_counter_ % 300 == 0) {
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
    transformer_->ResetScan(ranges_, intensities_);
    pending_points_.clear();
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
  double serial_latency_ms_{3.0};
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
  std::unique_ptr<umeonigiri_lidar::ScanPointTransformer> transformer_;
  umeonigiri_lidar::MotionHistoryBuffer motion_history_;
  std::vector<umeonigiri_lidar::PendingPoint> pending_points_;

  bool has_last_angle_{false};
  bool had_scan_subscriber_{false};
  double last_point_angle_deg_{0.0};
  uint64_t publish_counter_{0};

  std::vector<float> ranges_;
  std::vector<float> intensities_;
  std::vector<float> speckle_scratch_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::TimerBase::SharedPtr sub_sync_timer_;
  std::unique_ptr<umeonigiri_lidar::D500SensorSync> sensor_sync_;
  std::unique_ptr<umeonigiri_lidar::D500SerialTransport> transport_;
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
