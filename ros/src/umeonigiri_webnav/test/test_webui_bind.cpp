// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <chrono>

#include "umeonigiri_webnav/webui_bind.hpp"

namespace {

using namespace std::chrono_literals;

TEST(RetryUntilSucceeds, SucceedsOnFirstAttempt) {
  int calls = 0;
  const bool ok = umeonigiri_webnav::RetryUntilSucceeds(
      [&calls] {
        ++calls;
        return true;
      },
      100ms, 10ms);
  EXPECT_TRUE(ok);
  EXPECT_EQ(calls, 1);
}

// 前のスタックがポートを手放すまでの数回の失敗で諦めないこと。
TEST(RetryUntilSucceeds, SucceedsAfterTransientFailures) {
  int calls = 0;
  const bool ok = umeonigiri_webnav::RetryUntilSucceeds(
      [&calls] {
        ++calls;
        return calls >= 3;
      },
      2s, 10ms);
  EXPECT_TRUE(ok);
  EXPECT_EQ(calls, 3);
}

TEST(RetryUntilSucceeds, GivesUpAtTimeout) {
  int calls = 0;
  const auto started = std::chrono::steady_clock::now();
  const bool ok = umeonigiri_webnav::RetryUntilSucceeds(
      [&calls] {
        ++calls;
        return false;
      },
      100ms, 10ms);
  const auto elapsed = std::chrono::steady_clock::now() - started;
  EXPECT_FALSE(ok);
  EXPECT_GT(calls, 1);
  EXPECT_GE(elapsed, 100ms);
}

// 期限が尽きたら待たずに即 false (再試行間隔の分だけ無駄に寝ない)。
TEST(RetryUntilSucceeds, DoesNotSleepPastDeadline) {
  const auto started = std::chrono::steady_clock::now();
  EXPECT_FALSE(umeonigiri_webnav::RetryUntilSucceeds([] { return false; }, 50ms, 200ms));
  EXPECT_LT(std::chrono::steady_clock::now() - started, 200ms);
}

TEST(RetryUntilSucceeds, AbortsEarlyWhenStopRequested) {
  int calls = 0;
  const auto started = std::chrono::steady_clock::now();
  const bool ok = umeonigiri_webnav::RetryUntilSucceeds(
      [&calls] {
        ++calls;
        return false;
      },
      2s, 100ms, [&calls] { return calls >= 1; });
  EXPECT_FALSE(ok);
  EXPECT_EQ(calls, 1);
  EXPECT_LT(std::chrono::steady_clock::now() - started, 200ms);
}

}  // namespace
