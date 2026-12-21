// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <optional>
#include <string>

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

class ScopedWebUiPort {
 public:
  explicit ScopedWebUiPort(const char* value) {
    if (const char* old = std::getenv("MEISTER_WEBUI_PORT")) {
      old_ = old;
    }
    if (value == nullptr) {
      ::unsetenv("MEISTER_WEBUI_PORT");
    } else {
      ::setenv("MEISTER_WEBUI_PORT", value, 1);
    }
  }
  ~ScopedWebUiPort() {
    if (old_) {
      ::setenv("MEISTER_WEBUI_PORT", old_->c_str(), 1);
    } else {
      ::unsetenv("MEISTER_WEBUI_PORT");
    }
  }

 private:
  std::optional<std::string> old_;
};

TEST(ResolveWebUiPort, UsesDefaultWhenUnset) {
  ScopedWebUiPort scope(nullptr);
  EXPECT_EQ(umeonigiri_webnav::ResolveWebUiPort(), umeonigiri_webnav::kWebUiPort);
}

TEST(ResolveWebUiPort, HonorsValidOverride) {
  ScopedWebUiPort scope("8099");
  EXPECT_EQ(umeonigiri_webnav::ResolveWebUiPort(), 8099);
}

TEST(ResolveWebUiPort, RejectsInvalidValues) {
  for (const char* bad : {"", "0", "65536", "-1", "8088x"}) {
    ScopedWebUiPort scope(bad);
    EXPECT_EQ(umeonigiri_webnav::ResolveWebUiPort(), umeonigiri_webnav::kWebUiPort)
        << "value='" << bad << "'";
  }
}

}  // namespace
