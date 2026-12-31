#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "meister_protocol.h"

namespace umeonigiri_serial_bridge {

inline constexpr char kDefaultPort[] = "/dev/ttyUSB0";
inline constexpr int kDefaultBaud = 115200;

/// Serial I/O interface; Read() drains available bytes to avoid frame batching.
class SerialIo {
 public:
  virtual ~SerialIo() = default;

  /// Read up to max bytes; if timeout_ms > 0, wait for at least 1 byte then drain available bytes.
  virtual std::size_t Read(uint8_t* buf, std::size_t max, int timeout_ms) = 0;

  virtual void Write(const uint8_t* data, std::size_t len) = 0;
  virtual void Flush() = 0;
  virtual void ResetInputBuffer() = 0;

  /// DTR = IO0; must be deasserted (false) to avoid holding ESP32 in bootloader.
  virtual void SetDtr(bool high) = 0;

  /// RTS = EN; 1 asserts reset, 0 runs normally.
  virtual void SetRts(bool high) = 0;
};

/// Open serial port via libserial; set control_modem_lines=false for virtual ttys without DTR/RTS.
std::unique_ptr<SerialIo> OpenSerialPort(const std::string& path, int baud,
                                         bool control_modem_lines = true);

struct Feedback {
  std::array<int16_t, meister::proto::kNumDriveMotors> encoders{};
  uint8_t state = 0;
  uint8_t error_flags = 0;
  uint8_t estop_reason = 0;
  uint8_t last_rx_seq = 0;
  uint16_t rx_crc_err = 0;
  uint16_t bus_err_cnt = 0;
  uint32_t uptime_ms = 0;
  uint8_t seq = 0;
  // Protocol v2 kFbState carries no drive encoder counts; false stops zero-velocity injection.
  bool has_encoders = true;

  bool HasProtocolError() const {
    return (error_flags & meister::proto::kFbErrorProtocol) != 0;
  }
  bool EstopActive() const { return estop_reason != 0; }

  /// Format human-readable summary.
  std::string Describe() const;
};

Feedback DecodeStateFrame(const meister::proto::Frame& frame);

/// Decoded kFbSteerAngle (4WS actual steering angle, 0.1 deg; < -9000 means unread).
struct SteerFeedback {
  std::array<int16_t, meister::proto::kNumSteeringServos> angles_tenths{};
};

SteerFeedback DecodeSteerFeedbackFrame(const meister::proto::Frame& frame);

/// Decoded kFbServoHealth for one STS3235 ID (1..8).
struct ServoHealth {
  uint8_t servo_id = 0;
  int16_t pos_tenths = 0;
  int16_t load_permille = 0;
  uint8_t volt_dv = 0;
  uint8_t temp_c = 0;
  uint8_t hw_error = 0;
};

ServoHealth DecodeServoHealthFrame(const meister::proto::Frame& frame);

/// Decoded FB_IMU frame; yaw_tenths is CCW [0.1 deg, 0..3600], roll/pitch_tenths signed [0.1 deg].
struct ImuReport {
  int16_t yaw_tenths = 0;
  uint8_t calib = 0;  // BNO055 CALIB_STAT (sys/gyro/acc/mag, 2 bits each)
  int16_t roll_tenths = 0;
  int16_t pitch_tenths = 0;
};

ImuReport DecodeImuFrame(const meister::proto::Frame& frame);

/// Decoded FB_ARM_ANGLE frame; each entry is [0.1 deg], negative (< 0) means open-loop axis.
struct ArmFeedback {
  std::array<int16_t, meister::proto::kNumArmServos> angles_tenths{-1, -1, -1, -1};
};

ArmFeedback DecodeArmFeedbackFrame(const meister::proto::Frame& frame);

struct YawQuat {
  double z = 0.0;
  double w = 1.0;
};

/// Convert yaw [0.1 deg, 0..3600] to yaw-only quaternion. TODO(verify): check CW/CCW sign on hardware.
YawQuat YawTenthsToQuat(int16_t yaw_tenths);

/// Resolve /dev/serial/by-id symlink if present, otherwise return path.
std::string DescribePort(const std::string& path);

}  // namespace umeonigiri_serial_bridge
