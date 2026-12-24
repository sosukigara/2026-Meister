#include <unity.h>

#include <cmath>
#include <cstring>
#include <string>

#include "foc_protocol.h"

namespace {

constexpr size_t kExpectedCsvFields = 9;

void expect(const char* line, foc::Command want) {
  const foc::Request req = foc::classify(line);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(want), static_cast<uint8_t>(req.cmd));
}

void expectNoArg(const char* line, foc::Command want) {
  const foc::Request req = foc::classify(line);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(want), static_cast<uint8_t>(req.cmd));
  TEST_ASSERT_FALSE(req.has_arg);
}

void expectArg(const char* line, foc::Command want, float want_arg) {
  const foc::Request req = foc::classify(line);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(want), static_cast<uint8_t>(req.cmd));
  TEST_ASSERT_TRUE(req.has_arg);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, want_arg, req.arg);
}

void test_no_arg_commands() {
  expectNoArg("C", foc::Command::kCalibrate);
  expectNoArg("D", foc::Command::kDiagnose);
  expectNoArg("I", foc::Command::kProbeCurrent);
  expectNoArg("S", foc::Command::kStop);
  expectNoArg("s", foc::Command::kStop);
  expectNoArg("R", foc::Command::kRole);
  expectNoArg("?", foc::Command::kHelp);
  expectNoArg("c", foc::Command::kError);
}

void test_arg_commands() {
  expectArg("L 1.5", foc::Command::kSetCurrentLimit, 1.5f);
  expectArg("Z 0.8", foc::Command::kSetAlignVoltage, 0.8f);
  expectArg("T 1", foc::Command::kTorque, 1.0f);
  expectArg("T -1.25", foc::Command::kTorque, -1.25f);
  expectArg("W 30", foc::Command::kVelocity, 30.0f);
  expectArg("A 1.5708", foc::Command::kAngle, 1.5708f);
  expectArg("O 3", foc::Command::kOpenLoop, 3.0f);
  expectArg("P 14", foc::Command::kSetPolePairs, 14.0f);
  expectArg("V 0.3", foc::Command::kSetOpenLoopVoltage, 0.3f);
  expectArg("M 1", foc::Command::kSelectChannel, 1.0f);
  expectArg("  W  -12.5  \r", foc::Command::kVelocity, -12.5f);
  expectArg("T 1e2", foc::Command::kTorque, 100.0f);
}

void test_empty_line_is_not_an_error() {
  expect("", foc::Command::kNone);
  expect("   ", foc::Command::kNone);
  expect("\r\n", foc::Command::kNone);
}

void test_unknown_and_malformed() {
  expect("X", foc::Command::kError);
  expect("HELLO", foc::Command::kError);
  expect("T", foc::Command::kError);
  expect("L", foc::Command::kError);
  expect("O", foc::Command::kError);
  expect("P", foc::Command::kError);
  expect("V", foc::Command::kError);
  expect("M", foc::Command::kError);
  expect("I 1", foc::Command::kError);
  expect("N", foc::Command::kError);
  expect("G", foc::Command::kError);
  expect("N 2", foc::Command::kError);
  expect("G 3.14", foc::Command::kError);
  expect("W abc", foc::Command::kError);
  expect("T 1.0 junk", foc::Command::kError);
  expect("S now", foc::Command::kError);
  expect("? 5", foc::Command::kError);
  expect("T nan", foc::Command::kError);
  expect("T inf", foc::Command::kError);
  expect("T -inf", foc::Command::kError);
  expect("T 1e999", foc::Command::kError);
  TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(foc::Command::kError),
                          static_cast<uint8_t>(foc::classify(nullptr).cmd));
}

void test_csv_row_shape() {
  char row[foc::kCsvRowCap];
  const size_t n = foc::formatCsvRow(row, sizeof(row), 1.234f, 1, 5.4321f, -12.5f, 0.75f, 1,
                                     -0.25f, 3.5f, -0.125f);
  TEST_ASSERT_TRUE(n > 0);
  TEST_ASSERT_EQUAL_UINT8('\0', static_cast<uint8_t>(row[n]));
  TEST_ASSERT_EQUAL_size_t(kExpectedCsvFields, foc::csvFieldCount(row, n));
}

void test_csv_row_truncates_without_overflow() {
  char guarded[8];
  std::memset(guarded, 0x5A, sizeof(guarded));
  const size_t n =
      foc::formatCsvRow(guarded, 5, 1.0f, 0, 2.0f, 3.0f, 4.0f, 2, 5.0f, 6.0f, 7.0f);
  TEST_ASSERT_TRUE(n > 5);
  TEST_ASSERT_EQUAL_UINT8('\0', static_cast<uint8_t>(guarded[4]));
  for (size_t i = 5; i < sizeof(guarded); ++i) {
    TEST_ASSERT_EQUAL_UINT8(0x5A, static_cast<uint8_t>(guarded[i]));
  }
}

void test_csv_header_field_count_matches_row() {
  char row[foc::kCsvRowCap];
  const size_t n =
      foc::formatCsvRow(row, sizeof(row), 0.0f, 0, 0.0f, 0.0f, 0.0f, 0, 0.0f, 0.0f, 0.0f);
  const size_t hn = std::strlen(foc::kCsvHeader);
  TEST_ASSERT_EQUAL_UINT8('\0', static_cast<uint8_t>(foc::kCsvHeader[hn]));
  TEST_ASSERT_EQUAL_size_t(foc::csvFieldCount(foc::kCsvHeader, hn),
                           foc::csvFieldCount(row, n));
  TEST_ASSERT_EQUAL_size_t(kExpectedCsvFields, foc::csvFieldCount(foc::kCsvHeader, hn));
  TEST_ASSERT_EQUAL_size_t(0, foc::csvFieldCount(nullptr, 0));
}

void test_csv_row_sanitizes_non_finite_and_null_buffer() {
  char row[foc::kCsvRowCap];
  const size_t n = foc::formatCsvRow(row, sizeof(row), NAN, 0, INFINITY, -INFINITY,
                                     -0.0f, 1, NAN, INFINITY, -0.0001f);
  TEST_ASSERT_TRUE(n > 0);
  TEST_ASSERT_EQUAL_size_t(kExpectedCsvFields, foc::csvFieldCount(row, n));
  TEST_ASSERT_NULL(std::strstr(row, "nan"));
  TEST_ASSERT_NULL(std::strstr(row, "inf"));
  TEST_ASSERT_EQUAL_STRING("0.000,0,0.0000,0.0000,0.000,1,0.000,0.000,0.000", row);
  // nullptr with zero capacity must still report required length without crashing.
  TEST_ASSERT_EQUAL_size_t(n, foc::formatCsvRow(nullptr, 0, NAN, 0, INFINITY, -INFINITY,
                                                -0.0f, 1, NAN, INFINITY, -0.0001f));
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_no_arg_commands);
  RUN_TEST(test_arg_commands);
  RUN_TEST(test_empty_line_is_not_an_error);
  RUN_TEST(test_unknown_and_malformed);
  RUN_TEST(test_csv_row_shape);
  RUN_TEST(test_csv_row_truncates_without_overflow);
  RUN_TEST(test_csv_header_field_count_matches_row);
  RUN_TEST(test_csv_row_sanitizes_non_finite_and_null_buffer);
  return UNITY_END();
}
