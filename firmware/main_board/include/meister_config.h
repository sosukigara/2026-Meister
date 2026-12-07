#pragma once

#include <stdint.h>

#include "hal/generated_config.h"
#include "meister_protocol.h"

#ifndef MSTE_UART_BAUD
#define MSTE_UART_BAUD 115200
#endif

// Protocol UART (Serial2) pins; unused when MSTE_UART_BACKEND_USB0=1.
#ifndef MSTE_UART_RX_PIN
#define MSTE_UART_RX_PIN 16
#endif
#ifndef MSTE_UART_TX_PIN
#define MSTE_UART_TX_PIN 17
#endif

// 0 = Serial2 (GPIO16/17), 1 = UART0 (USB, disables MSTE_LOG)
#ifndef MSTE_UART_BACKEND_USB0
#define MSTE_UART_BACKEND_USB0 0
#endif

#if MSTE_UART_BACKEND_USB0
#define MSTE_PROTO_PORT_NAME "usb0"
#define MSTE_LOG(...) ((void)0)
#else
#define MSTE_PROTO_PORT_NAME "serial2"
#define MSTE_LOG(...) Serial.printf(__VA_ARGS__)
#endif

#ifndef MSTE_FEEDBACK_HZ
#define MSTE_FEEDBACK_HZ 100
#endif

static_assert(1000 % MSTE_FEEDBACK_HZ == 0,
              "MSTE_FEEDBACK_HZ must divide 1000 (1000 % HZ == 0); "
              "e.g. 50/100/125/200/250/500 -- 1000/HZ is integer milliseconds");

#ifndef MSTE_ENABLE_IMU
#define MSTE_ENABLE_IMU 1
#endif

// BNO055 I2C pins (non-conflicting with Serial1 bus UART on TX27/RX13).
#ifndef MSTE_IMU_SDA_PIN
#define MSTE_IMU_SDA_PIN 25
#endif
#ifndef MSTE_IMU_SCL_PIN
#define MSTE_IMU_SCL_PIN 26
#endif

// TODO: verify BNO055 ADDR pin wiring (0x28 = GND, 0x29 = VDD).
#ifndef MSTE_IMU_ADDR
#define MSTE_IMU_ADDR 0x28
#endif

#ifndef MSTE_IMU_HZ
#define MSTE_IMU_HZ 20
#endif
static_assert(1000 % MSTE_IMU_HZ == 0,
              "MSTE_IMU_HZ must divide 1000");

// TODO: enable only after bus servo hardware & register map are verified.
#ifndef MSTE_ENABLE_BUS_SERVO
#define MSTE_ENABLE_BUS_SERVO 0
#endif

#ifndef MSTE_BUS_BAUD
#define MSTE_BUS_BAUD 1000000
#endif

// 0 = Serial1 (TTL/UART), 1 = UART0 (USB)
#ifndef MSTE_BUS_UART0
#define MSTE_BUS_UART0 0
#endif

#ifndef MSTE_CONTROL_HZ
#define MSTE_CONTROL_HZ 100
#endif
static_assert(1000 % MSTE_CONTROL_HZ == 0,
              "MSTE_CONTROL_HZ must divide 1000");

// Round-robin read chunk size per cycle to bound half-duplex turnaround latency.
#ifndef MSTE_BUS_READ_CHUNK
#define MSTE_BUS_READ_CHUNK 2
#endif

#ifndef MSTE_BUS_RESP_TIMEOUT_US
#define MSTE_BUS_RESP_TIMEOUT_US 3000  // TODO: verify against STS3215 datasheet
#endif

#ifndef MSTE_BUS_INTER_FRAME_GAP_US
#define MSTE_BUS_INTER_FRAME_GAP_US 200  // TODO: verify against STS3215 datasheet
#endif

// Half-duplex TX/RX direction pin (-1 if handled by adapter hardware).
#ifndef MSTE_BUS_DIR_PIN
#define MSTE_BUS_DIR_PIN -1
#endif

#if MSTE_BUS_UART0
#define MSTE_BUS_PORT_NAME "uart0"
#else
#define MSTE_BUS_PORT_NAME "serial1"
#endif

namespace meister {
namespace config {

constexpr const char* kProtoPortName = MSTE_PROTO_PORT_NAME;
constexpr uint32_t kProtoBaudActive = MSTE_UART_BAUD;
constexpr int8_t kProtoRxPinActive = MSTE_UART_RX_PIN;
constexpr int8_t kProtoTxPinActive = MSTE_UART_TX_PIN;
constexpr bool kProtoUseUsb0 = (MSTE_UART_BACKEND_USB0 != 0);
constexpr uint32_t kFeedbackIntervalMsActive = 1000u / MSTE_FEEDBACK_HZ;
constexpr uint32_t kCommandTimeoutMs = 500;

constexpr bool kImuEnabled = MSTE_ENABLE_IMU != 0;
constexpr uint8_t kImuSdaPin = MSTE_IMU_SDA_PIN;
constexpr uint8_t kImuSclPin = MSTE_IMU_SCL_PIN;
constexpr uint8_t kImuAddr = MSTE_IMU_ADDR;
constexpr uint32_t kImuIntervalMs = 1000u / MSTE_IMU_HZ;

constexpr uint8_t kNumArmBus = kPlannedArmBusCount;
constexpr uint8_t kNumGripper = kPlannedGripperCount;

// Bus servo IDs: 1..4 = steering, 5..7 = arm (TODO: match hardware IDs).
constexpr uint8_t kSteeringFirstId = 1;
constexpr uint8_t kArmFirstId      = 5;

constexpr uint8_t SteeringId(uint8_t index) {
  return kSteeringFirstId + index;
}
constexpr uint8_t ArmId(uint8_t index) {
  return kArmFirstId + index;
}

// Bus UART1 pins (moved to TX27/RX13 to avoid IMU I2C on 25/26).
#ifndef MSTE_BUS_TX_PIN
#define MSTE_BUS_TX_PIN 27
#endif
#ifndef MSTE_BUS_RX_PIN
#define MSTE_BUS_RX_PIN 13
#endif

#if MSTE_ENABLE_IMU && MSTE_ENABLE_BUS_SERVO && !MSTE_BUS_UART0 && \
    (MSTE_BUS_TX_PIN == MSTE_IMU_SDA_PIN ||                         \
     MSTE_BUS_TX_PIN == MSTE_IMU_SCL_PIN ||                         \
     MSTE_BUS_RX_PIN == MSTE_IMU_SDA_PIN ||                         \
     MSTE_BUS_RX_PIN == MSTE_IMU_SCL_PIN)
#error "Bus UART1 pins conflict with IMU I2C pins. Reassign MSTE_BUS_* or MSTE_IMU_*."
#endif

// DS 150 kg PWM servos (4 rocker + 1 shoulder) at 50 Hz.
#ifndef MSTE_PWM_SERVO_PIN0
#define MSTE_PWM_SERVO_PIN0 4
#define MSTE_PWM_SERVO_PIN1 5
#define MSTE_PWM_SERVO_PIN2 23
#define MSTE_PWM_SERVO_PIN3 32
#define MSTE_PWM_SERVO_PIN4 33
#endif

// TODO: trim to the 4 wired steering channels once harness pinout is confirmed.
#ifndef MSTE_STEER_PIN0
#define MSTE_STEER_PIN0 4
#define MSTE_STEER_PIN1 5
#define MSTE_STEER_PIN2 15
#define MSTE_STEER_PIN3 18
#define MSTE_STEER_PIN4 19
#define MSTE_STEER_PIN5 21
#endif

#ifndef MSTE_ARM_PIN0
#define MSTE_ARM_PIN0 22
#define MSTE_ARM_PIN1 23
#define MSTE_ARM_PIN2 32
#endif
#ifndef MSTE_ARM_PIN3
#define MSTE_ARM_PIN3 33
#endif

// GPIO12 is a strapping pin; reassign on production hardware.
#ifndef MSTE_GRIPPER_PIN
#define MSTE_GRIPPER_PIN 12
#endif

constexpr int8_t kSteerPinsActive[kNumSteeringServos] = {
    MSTE_STEER_PIN0, MSTE_STEER_PIN1, MSTE_STEER_PIN2,
    MSTE_STEER_PIN3, MSTE_STEER_PIN4, MSTE_STEER_PIN5,
};
constexpr int8_t kArmPinsActive[kNumArmServos] = {
    MSTE_ARM_PIN0, MSTE_ARM_PIN1, MSTE_ARM_PIN2, MSTE_ARM_PIN3,
};
constexpr int8_t kGripperPinActive = MSTE_GRIPPER_PIN;

}  // namespace config
}  // namespace meister
