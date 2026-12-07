#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

#include "umeonigiri_serial_bridge/cli_number.hpp"
#include "umeonigiri_serial_bridge/comm_check.hpp"
#include "umeonigiri_serial_bridge/serial_io.hpp"

namespace {

void PrintUsage() {
  std::printf(
      "usage: umeonigiri_comm_check [--port PATH] [--baud N] [--timeout SEC] [--no-reset] [--skip-arm]\n"
      "\n"
      "ESP32 とのプロトコル通信を検証する。\n"
      "注意: CMD_ARM_ANGLE は絶対角 0 度を送るため、実機アーム接続時は --skip-arm を指定すること。\n"
      "  uplink    FB_STATE を受け取れるか\n"
      "  downlink  中立コマンドが通るか（フレーム長の検証）\n"
      "  err_flag  壊したフレームでエラーフラグが立つか（判定基準の裏取り）\n");
}

}  // namespace

int main(int argc, char** argv) {
  using namespace umeonigiri_serial_bridge;

  std::string port = kDefaultPort;
  int baud = kDefaultBaud;
  double timeout = kDefaultTimeoutS;
  bool reset = true;
  bool include_arm = true;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&](const char* name) -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "ERROR: %s には値が必要です\n", name);
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--port") {
      port = next("--port");
    } else if (arg == "--baud") {
      baud = ParsePositiveIntArgument(next("--baud").c_str(), "--baud");
    } else if (arg == "--timeout") {
      timeout = ParsePositiveDoubleArgument(next("--timeout").c_str(), "--timeout");
    } else if (arg == "--no-reset") {
      reset = false;
    } else if (arg == "--skip-arm") {
      include_arm = false;
    } else if (arg == "-h" || arg == "--help") {
      PrintUsage();
      return 0;
    } else {
      std::fprintf(stderr, "ERROR: 不明な引数 %s\n", arg.c_str());
      PrintUsage();
      return 2;
    }
  }

  std::printf("port: %s  (%s)  baud: %d\n", port.c_str(), DescribePort(port).c_str(), baud);
  CheckResult result;
  try {
    result = RunCommCheck(
        port, baud, timeout, reset,
        [](const std::string& p, int b) { return std::shared_ptr<SerialIo>(OpenSerialPort(p, b)); },
        include_arm);
  } catch (const CommError& e) {
    std::fprintf(stderr, "FAIL: %s\n", e.what());
    return 1;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "ERROR: %s\n", e.what());
    return 1;
  }

  for (const auto& step : result.steps) {
    std::printf("  [OK] %-9s %s\n", step.name.c_str(), step.detail.c_str());
  }
  if (!result.note.empty()) {
    std::printf("note: %s\n", result.note.c_str());
  }
  std::printf("PASS: PC と ESP32 の通信を確認しました。\n");
  return 0;
}
