// SPDX-License-Identifier: MIT
#pragma once

#include <chrono>
#include <functional>

namespace umeonigiri_webnav {

// Web UI の listen ポート既定値。サーバ本体と bind 再試行で同じ値を使う。
constexpr int kWebUiPort = 8088;

// MEISTER_WEBUI_PORT (1..65535) を優先し、未設定・不正値なら kWebUiPort を返す。
// 起動スクリプトのヘルスチェックと実際の listen ポートを一致させる。
int ResolveWebUiPort();

// 再起動直後は前のスタックがまだポートを手放していないことがある。
// 一度の失敗でプロセスごと落ちると Web UI が無いまま動作し続けるので、期限まで粘る。
constexpr std::chrono::milliseconds kBindRetryInterval{200};
constexpr std::chrono::milliseconds kBindRetryTimeout{10000};

// attempt が true を返すまで interval 間隔で再試行する。timeout を過ぎたら false。
// 判定と待機だけを担い、ソケットには触れないので単体テストできる。
bool RetryUntilSucceeds(const std::function<bool()>& attempt,
                        std::chrono::milliseconds timeout,
                        std::chrono::milliseconds interval,
                        const std::function<bool()>& should_stop = nullptr);

}  // namespace umeonigiri_webnav
