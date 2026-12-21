// SPDX-License-Identifier: MIT
#include "umeonigiri_webnav/webui_bind.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <thread>

namespace umeonigiri_webnav {

int ResolveWebUiPort() {
  const char* env = std::getenv("MEISTER_WEBUI_PORT");
  if (env == nullptr || env[0] == '\0') {
    return kWebUiPort;
  }
  char* end = nullptr;
  errno = 0;
  const long parsed = std::strtol(env, &end, 10);
  if (errno == 0 && end != env && *end == '\0' && parsed >= 1 && parsed <= 65535) {
    return static_cast<int>(parsed);
  }
  return kWebUiPort;
}

bool RetryUntilSucceeds(const std::function<bool()>& attempt,
                        std::chrono::milliseconds timeout,
                        std::chrono::milliseconds interval,
                        const std::function<bool()>& should_stop) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (true) {
    if (should_stop && should_stop()) {
      return false;
    }
    if (attempt()) {
      return true;
    }
    if (should_stop && should_stop()) {
      return false;
    }
    // 締切を過ぎたうえで丸ごと 1 間隔寝ると、期限を最大 interval 超えて待ってしまう。
    // 切り捨てると締切の手前で打ち切ってしまうので、切り上げて期限までは粘る。
    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(
        deadline - std::chrono::steady_clock::now());
    if (remaining <= std::chrono::milliseconds::zero()) {
      return false;
    }
    std::this_thread::sleep_for(std::min(interval, remaining));
  }
}

}  // namespace umeonigiri_webnav
