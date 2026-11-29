#pragma once

#include <stdint.h>

namespace meister_imu {
namespace config {

// 送信周期とボーレート。設定の唯一の出所（R2）。
constexpr uint32_t kTxIntervalMs = 20;      // 50 Hz（ROS 2 オドメトリ 50 Hz と同期）
constexpr uint32_t kDrawIntervalMs = 33;    // 画面更新 30 Hz（描画負荷を半減し IMU 周期ジッタを抑制）
constexpr uint32_t kSerialBaud = 115200;
// この期間以上 IMU から新鮮な値が来なければ status に kImuMissing を立てる。
constexpr uint32_t kImuFreshTimeoutMs = 1000;

// プロトコル上の固定小数点スケール（実測値ではなく表現の選択）。
// 出典: M5Unified の imu_data_t は accel = G, gyro = deg/s。
// https://context7.com/m5stack/m5unified/llms.txt
constexpr float kAccelScale = 1000.0f;  // 1 G = 1000 count (milli-G)
constexpr float kGyroScale = 100.0f;    // 1 deg/s = 100 count

// 数学定数（画面表示・傾き補正で使用）。
constexpr float kRadToDeg = 57.29577951308232f;
constexpr float kDegToRad = 0.017453292519943295f;

// yaw 積分のガード値。長い停頓や縦向きでは積分が発散するため制限する。
constexpr float kYawMaxDtS = 1.0f;
constexpr float kYawMinCosPitch = 0.2f;
// 起動直後に静止している間にジャイロの零点を平均して取る時間。
constexpr uint32_t kYawCalibrationMs = 1500;
// 静止検出時のバイアス追従係数（1 サンプルあたり）。
constexpr float kYawBiasAdaptRate = 0.01f;
// 静止とみなすバイアス補正後角速度の閾値 [deg/s]。
constexpr float kYawStillGyroThreshold = 2.0f;
// ジャイロの一次ローパス係数。積分のランダムウォークを抑える。
constexpr float kYawGyroLowpassAlpha = 0.35f;
// 傾き補正用加速度のローパス・相補フィルタ係数・重力判定許容幅 [G]。
constexpr float kYawAccelLowpassAlpha = 0.15f;
constexpr float kYawAccelValidTolerance = 0.15f;
constexpr float kTiltComplementaryAlpha = 0.96f;

}  // namespace config
}  // namespace meister_imu
