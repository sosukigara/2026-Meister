#include <unity.h>

#include <cstring>

#include "adjust_command.h"
#include "push_button_logic.h"
#include "servo_adjust_config.h"
#include "servo_adjust_math.h"
#include "servo_adjust_state.h"

namespace {

using servo_adjust::ButtonEvent;
using servo_adjust::Command;
using servo_adjust::CommandType;
using servo_adjust::ParseCommand;
using servo_adjust::PushButtonLogic;
using servo_adjust::ServoAdjustState;

void expectCommand(const char* line, CommandType type, int32_t value = 0) {
  const Command cmd = ParseCommand(line);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(type), static_cast<uint8_t>(cmd.type));
  if (type != CommandType::kInvalid && type != CommandType::kNone) {
    TEST_ASSERT_EQUAL_INT32(value, cmd.value);
  }
}

void test_math_clamp() {
  TEST_ASSERT_EQUAL_UINT16(1000, servo_adjust::ClampPulseUs(500, 1000, 2000));
  TEST_ASSERT_EQUAL_UINT16(2000, servo_adjust::ClampPulseUs(2500, 1000, 2000));
  TEST_ASSERT_EQUAL_UINT16(1500, servo_adjust::ClampPulseUs(1500, 1000, 2000));
}

void test_math_duty() {
  TEST_ASSERT_EQUAL_UINT32(4915, servo_adjust::PulseUsToDuty(1500, 50, 16));
  TEST_ASSERT_EQUAL_UINT32(6554, servo_adjust::PulseUsToDuty(2000, 50, 16));
  TEST_ASSERT_EQUAL_UINT32(3277, servo_adjust::PulseUsToDuty(1000, 50, 16));
  TEST_ASSERT_EQUAL_UINT32(19, servo_adjust::PulseUsToDuty(1500, 50, 8));
  TEST_ASSERT_EQUAL_UINT32(0, servo_adjust::PulseUsToDuty(1500, 0, 16));
  TEST_ASSERT_EQUAL_UINT32(0, servo_adjust::PulseUsToDuty(1500, 50, 0));
  TEST_ASSERT_EQUAL_UINT32(255, servo_adjust::PulseUsToDuty(20000, 50, 8));
}

void test_math_angle_roundtrip() {
  TEST_ASSERT_EQUAL_INT32(0, servo_adjust::EstimateAngleTenths(1000, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(900, servo_adjust::EstimateAngleTenths(1500, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(1800, servo_adjust::EstimateAngleTenths(2000, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(450, servo_adjust::EstimateAngleTenths(1250, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(0, servo_adjust::EstimateAngleTenths(1500, 2000, 1000));

  TEST_ASSERT_EQUAL_INT32(1000, servo_adjust::AngleTenthsToPulseUs(0, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(1500, servo_adjust::AngleTenthsToPulseUs(900, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(2000, servo_adjust::AngleTenthsToPulseUs(1800, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(1250, servo_adjust::AngleTenthsToPulseUs(450, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(1000, servo_adjust::AngleTenthsToPulseUs(-100, 1000, 2000));
  TEST_ASSERT_EQUAL_INT32(2000, servo_adjust::AngleTenthsToPulseUs(9999, 1000, 2000));
}

void test_button_short_press() {
  PushButtonLogic button(30, 800);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(true, 0)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(true, 29)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(true, 30)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(false, 100)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(false, 129)));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ButtonEvent::kShortPress),
      static_cast<uint8_t>(button.Update(false, 130)));
}

void test_button_debounce_rejects_bounce() {
  PushButtonLogic button(30, 800);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(true, 0)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(false, 5)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(false, 40)));
}

void test_button_long_press_fires_once_without_short() {
  PushButtonLogic button(30, 800);
  button.Update(true, 0);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(true, 30)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(true, 829)));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(ButtonEvent::kLongPress),
      static_cast<uint8_t>(button.Update(true, 830)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(true, 900)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(false, 1000)));
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(ButtonEvent::kNone),
                          static_cast<uint8_t>(button.Update(false, 1030)));
}

void test_state_preset_cycle() {
  ServoAdjustState state(1000, 2000, 1500, 50, 1000);
  TEST_ASSERT_EQUAL_UINT16(1500, state.pulseUs());
  TEST_ASSERT_EQUAL_UINT16(1000, state.OnShortPress());
  TEST_ASSERT_EQUAL_UINT16(2000, state.OnShortPress());
  TEST_ASSERT_EQUAL_UINT16(1500, state.OnShortPress());
  TEST_ASSERT_EQUAL_UINT16(1000, state.OnShortPress());
}

void test_state_angle_and_jog() {
  ServoAdjustState state(1000, 2000, 1500, 50, 1000);
  state.SetAngleTenths(450);
  TEST_ASSERT_EQUAL_UINT16(1250, state.pulseUs());
  state.SetAngleTenths(1800);
  TEST_ASSERT_EQUAL_UINT16(2000, state.pulseUs());
  state.SetAngleTenths(9999);
  TEST_ASSERT_EQUAL_UINT16(2000, state.pulseUs());
  state.SetAngleTenths(-500);
  TEST_ASSERT_EQUAL_UINT16(1000, state.pulseUs());

  state.SetPulseUs(1500);
  state.JogSteps(2);
  TEST_ASSERT_EQUAL_UINT16(1600, state.pulseUs());
  state.JogSteps(-3);
  TEST_ASSERT_EQUAL_UINT16(1450, state.pulseUs());
  state.SetPulseUs(1990);
  state.JogSteps(1);
  TEST_ASSERT_EQUAL_UINT16(2000, state.pulseUs());
  state.JogSteps(-100);
  TEST_ASSERT_EQUAL_UINT16(1000, state.pulseUs());
}

void test_state_sweep_triangle_and_bounce() {
  ServoAdjustState state(1000, 2000, 1500, 50, 1000);
  TEST_ASSERT_TRUE(state.ToggleSweep(0));
  TEST_ASSERT_FALSE(state.UpdateSweep(0));
  TEST_ASSERT_TRUE(state.UpdateSweep(250));
  TEST_ASSERT_EQUAL_UINT16(1750, state.pulseUs());
  TEST_ASSERT_TRUE(state.UpdateSweep(500));
  TEST_ASSERT_EQUAL_UINT16(2000, state.pulseUs());
  TEST_ASSERT_TRUE(state.UpdateSweep(750));
  TEST_ASSERT_EQUAL_UINT16(1750, state.pulseUs());
  TEST_ASSERT_TRUE(state.UpdateSweep(1000));
  TEST_ASSERT_EQUAL_UINT16(1500, state.pulseUs());
  TEST_ASSERT_TRUE(state.UpdateSweep(1250));
  TEST_ASSERT_EQUAL_UINT16(1250, state.pulseUs());
  TEST_ASSERT_TRUE(state.UpdateSweep(1500));
  TEST_ASSERT_EQUAL_UINT16(1000, state.pulseUs());
  TEST_ASSERT_TRUE(state.UpdateSweep(1750));
  TEST_ASSERT_EQUAL_UINT16(1250, state.pulseUs());
  TEST_ASSERT_TRUE(state.sweeping());
  TEST_ASSERT_FALSE(state.ToggleSweep(1800));
  TEST_ASSERT_FALSE(state.UpdateSweep(2000));
  TEST_ASSERT_EQUAL_UINT16(1250, state.pulseUs());
}

void test_state_short_press_stops_sweep_to_neutral() {
  ServoAdjustState state(1000, 2000, 1500, 50, 1000);
  state.ToggleSweep(0);
  TEST_ASSERT_TRUE(state.UpdateSweep(300));
  TEST_ASSERT_EQUAL_UINT16(1800, state.pulseUs());
  TEST_ASSERT_EQUAL_UINT16(1500, state.OnShortPress());
  TEST_ASSERT_FALSE(state.sweeping());
  TEST_ASSERT_FALSE(state.UpdateSweep(400));
  TEST_ASSERT_EQUAL_UINT16(1500, state.pulseUs());
}

void test_state_manual_move_stops_sweep() {
  ServoAdjustState state(1000, 2000, 1500, 50, 1000);
  state.ToggleSweep(0);
  state.UpdateSweep(100);
  TEST_ASSERT_TRUE(state.sweeping());
  state.JogSteps(1);
  TEST_ASSERT_FALSE(state.sweeping());
  TEST_ASSERT_EQUAL_UINT16(1650, state.pulseUs());
}

void test_state_limits_and_validation() {
  ServoAdjustState state(1000, 2000, 1500, 50, 1000);
  TEST_ASSERT_FALSE(state.SetMinUs(499));
  TEST_ASSERT_FALSE(state.SetMinUs(2000));
  TEST_ASSERT_FALSE(state.SetMinUs(2501));
  TEST_ASSERT_TRUE(state.SetMinUs(900));
  TEST_ASSERT_EQUAL_UINT16(900, state.minUs());

  TEST_ASSERT_FALSE(state.SetMaxUs(2501));
  TEST_ASSERT_FALSE(state.SetMaxUs(900));
  TEST_ASSERT_TRUE(state.SetMaxUs(2100));
  TEST_ASSERT_EQUAL_UINT16(2100, state.maxUs());

  TEST_ASSERT_FALSE(state.SetNeutralUs(899));
  TEST_ASSERT_FALSE(state.SetNeutralUs(2101));
  TEST_ASSERT_TRUE(state.SetNeutralUs(1600));
  TEST_ASSERT_EQUAL_UINT16(1600, state.neutralUs());

  TEST_ASSERT_TRUE(state.SetMinUs(1700));
  TEST_ASSERT_EQUAL_UINT16(1700, state.neutralUs());

  TEST_ASSERT_FALSE(state.SetStepUs(4));
  TEST_ASSERT_FALSE(state.SetStepUs(501));
  TEST_ASSERT_TRUE(state.SetStepUs(10));
  TEST_ASSERT_EQUAL_UINT16(10, state.stepUs());
}

void test_state_limit_change_clamps_pulse_and_neutral() {
  ServoAdjustState state(1000, 2000, 1950, 50, 1000);
  state.SetPulseUs(1990);
  TEST_ASSERT_TRUE(state.SetMaxUs(1900));
  TEST_ASSERT_EQUAL_UINT16(1900, state.pulseUs());
  TEST_ASSERT_EQUAL_UINT16(1900, state.neutralUs());
  TEST_ASSERT_FALSE(state.SetMinUs(1900));
  TEST_ASSERT_FALSE(state.SetMinUs(1950));
  state.SetPulseUs(1000);
  TEST_ASSERT_TRUE(state.SetMinUs(1100));
  TEST_ASSERT_EQUAL_UINT16(1100, state.pulseUs());
}

void test_command_basic_commands() {
  expectCommand("", CommandType::kNone);
  expectCommand("   \t ", CommandType::kNone);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CommandType::kInvalid),
                          static_cast<uint8_t>(ParseCommand(nullptr).type));
  expectCommand("?", CommandType::kHelp);
  expectCommand("? 1", CommandType::kInvalid);
  expectCommand("i", CommandType::kInfo);
  expectCommand("I", CommandType::kInfo);
  expectCommand("c", CommandType::kNeutral);
  expectCommand("C", CommandType::kNeutral);
  expectCommand("s", CommandType::kToggleSweep);
  expectCommand("o", CommandType::kOutputOff);
  expectCommand("on", CommandType::kOutputOn);
  expectCommand("ON", CommandType::kOutputOn);
  expectCommand("o 1", CommandType::kInvalid);
}

void test_command_angle_and_pulse() {
  expectCommand("a 90", CommandType::kSetAngle, 900);
  expectCommand("a 45.5", CommandType::kSetAngle, 455);
  expectCommand("a 90.55", CommandType::kSetAngle, 906);
  expectCommand("a 90.99", CommandType::kSetAngle, 910);
  expectCommand("a 180", CommandType::kSetAngle, 1800);
  expectCommand("A 0", CommandType::kSetAngle, 0);
  expectCommand("a .5", CommandType::kSetAngle, 5);
  expectCommand("a", CommandType::kInvalid);
  expectCommand("a -5", CommandType::kInvalid);
  expectCommand("a 90.", CommandType::kInvalid);
  expectCommand("a 90 junk", CommandType::kInvalid);

  expectCommand("1500", CommandType::kSetPulse, 1500);
  expectCommand("0", CommandType::kSetPulse, 0);
  expectCommand("1500 ", CommandType::kSetPulse, 1500);
  expectCommand("1500x", CommandType::kInvalid);
  expectCommand("1500 2", CommandType::kInvalid);
}

void test_command_limits_and_jog() {
  expectCommand("mn 900", CommandType::kSetMin, 900);
  expectCommand("mx 2100", CommandType::kSetMax, 2100);
  expectCommand("nt 1500", CommandType::kSetNeutral, 1500);
  expectCommand("st 25", CommandType::kSetStep, 25);
  expectCommand("mn", CommandType::kInvalid);
  expectCommand("mn x", CommandType::kInvalid);
  expectCommand("mx 2000 1", CommandType::kInvalid);

  expectCommand("+", CommandType::kJogUp, 1);
  expectCommand("+ 3", CommandType::kJogUp, 3);
  expectCommand("+3", CommandType::kJogUp, 3);
  expectCommand("-", CommandType::kJogDown, 1);
  expectCommand("- 2", CommandType::kJogDown, 2);
  expectCommand("-2", CommandType::kJogDown, 2);
  expectCommand("+ -1", CommandType::kInvalid);
  expectCommand("- -1", CommandType::kInvalid);
  expectCommand("+ abc", CommandType::kInvalid);
}

void test_command_unknown_and_too_long() {
  expectCommand("abc", CommandType::kInvalid);
  expectCommand("abcdefgh", CommandType::kInvalid);
  expectCommand("a 1 extra", CommandType::kInvalid);
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_math_clamp);
  RUN_TEST(test_math_duty);
  RUN_TEST(test_math_angle_roundtrip);
  RUN_TEST(test_button_short_press);
  RUN_TEST(test_button_debounce_rejects_bounce);
  RUN_TEST(test_button_long_press_fires_once_without_short);
  RUN_TEST(test_state_preset_cycle);
  RUN_TEST(test_state_angle_and_jog);
  RUN_TEST(test_state_sweep_triangle_and_bounce);
  RUN_TEST(test_state_short_press_stops_sweep_to_neutral);
  RUN_TEST(test_state_manual_move_stops_sweep);
  RUN_TEST(test_state_limits_and_validation);
  RUN_TEST(test_state_limit_change_clamps_pulse_and_neutral);
  RUN_TEST(test_command_basic_commands);
  RUN_TEST(test_command_angle_and_pulse);
  RUN_TEST(test_command_limits_and_jog);
  RUN_TEST(test_command_unknown_and_too_long);
  return UNITY_END();
}
