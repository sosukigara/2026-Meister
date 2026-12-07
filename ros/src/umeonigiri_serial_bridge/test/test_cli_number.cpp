// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include "umeonigiri_serial_bridge/cli_number.hpp"

namespace {

using umeonigiri_serial_bridge::ParseDoubleArgument;
using umeonigiri_serial_bridge::ParseIntArgument;
using umeonigiri_serial_bridge::ParsePositiveDoubleArgument;
using umeonigiri_serial_bridge::ParsePositiveIntArgument;

}  // namespace

TEST(CliNumber, ParsesValidIntegers) {
  EXPECT_EQ(ParseIntArgument("115200", "--baud"), 115200);
  EXPECT_EQ(ParseIntArgument("-1", "--baud"), -1);
  EXPECT_EQ(ParseIntArgument("0", "--baud"), 0);
}

TEST(CliNumber, ParsesValidDoubles) {
  EXPECT_DOUBLE_EQ(ParseDoubleArgument("3.5", "--timeout"), 3.5);
  EXPECT_DOUBLE_EQ(ParseDoubleArgument("100", "--expect-hz"), 100.0);
  EXPECT_DOUBLE_EQ(ParseDoubleArgument("-0.25", "--duration"), -0.25);
}

TEST(CliNumber, RejectsNonNumeric) {
  EXPECT_EXIT(ParseIntArgument("abc", "--baud"), ::testing::ExitedWithCode(2), "");
  EXPECT_EXIT(ParseDoubleArgument("abc", "--timeout"), ::testing::ExitedWithCode(2), "");
}

TEST(CliNumber, RejectsTrailingGarbage) {
  EXPECT_EXIT(ParseIntArgument("115200abc", "--baud"), ::testing::ExitedWithCode(2), "");
  EXPECT_EXIT(ParseDoubleArgument("3.5s", "--timeout"), ::testing::ExitedWithCode(2), "");
}

TEST(CliNumber, RejectsNonFinite) {
  EXPECT_EXIT(ParseDoubleArgument("nan", "--expect-hz"), ::testing::ExitedWithCode(2), "");
  EXPECT_EXIT(ParseDoubleArgument("inf", "--expect-hz"), ::testing::ExitedWithCode(2), "");
  EXPECT_EXIT(ParseDoubleArgument("1e999", "--expect-hz"), ::testing::ExitedWithCode(2), "");
}

TEST(CliNumber, PositiveParsersRejectZeroAndNegative) {
  EXPECT_EQ(ParsePositiveIntArgument("115200", "--baud"), 115200);
  EXPECT_DOUBLE_EQ(ParsePositiveDoubleArgument("2.5", "--timeout"), 2.5);
  EXPECT_EXIT(ParsePositiveIntArgument("0", "--baud"), ::testing::ExitedWithCode(2), "");
  EXPECT_EXIT(ParsePositiveIntArgument("-9600", "--baud"), ::testing::ExitedWithCode(2), "");
  EXPECT_EXIT(ParsePositiveDoubleArgument("0", "--duration"), ::testing::ExitedWithCode(2), "");
  EXPECT_EXIT(ParsePositiveDoubleArgument("-1.0", "--duration"), ::testing::ExitedWithCode(2), "");
}
