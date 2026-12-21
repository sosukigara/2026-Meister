#include "umeonigiri_serial_bridge/comm_check.hpp"

#include <chrono>
#include <cstdio>
#include <thread>

#include "umeonigiri_serial_bridge/frames.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace umeonigiri_serial_bridge {
namespace {

namespace proto = meister::proto;

constexpr int kPollMs = 2;

double NowSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

void WriteAll(SerialIo& link, const std::vector<std::vector<uint8_t>>& frames) {
  for (const auto& frame : frames) {
    link.Write(frame.data(), frame.size());
  }
  link.Flush();
}

/// Pulse EN (RTS) to reset ESP32 (active-LOW); caller must deassert DTR (IO0) first.
void ResetEsp32(SerialIo& link) {
  link.SetRts(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  link.SetRts(false);
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
}

std::vector<Feedback> CollectFeedback(SerialIo& link, StreamFrameParser& parser,
                                       double deadline, std::size_t want) {
  std::vector<Feedback> found;
  uint8_t buf[256];
  std::vector<proto::Frame> frames;
  while (NowSeconds() < deadline && found.size() < want) {
    const std::size_t n = link.Read(buf, sizeof(buf), kPollMs);
    if (n == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(kPollMs));
      continue;
    }
    frames.clear();
    parser.Feed(buf, n, &frames);
    for (const auto& frame : frames) {
      if (frame.type != proto::kFbState) {
        continue;
      }
      found.push_back(DecodeStateFrame(frame));
    }
  }
  return found;
}

bool WaitProtocolError(SerialIo& link, StreamFrameParser& parser, double deadline) {
  uint8_t buf[256];
  std::vector<meister::proto::Frame> frames;
  while (NowSeconds() < deadline) {
    const std::size_t n = link.Read(buf, sizeof(buf), 2);
    if (n == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }
    frames.clear();
    parser.Feed(buf, n, &frames);
    for (const auto& f : frames) {
      if (f.type != meister::proto::kFbState) continue;
      const auto fb = DecodeStateFrame(f);
      if (fb.HasProtocolError()) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace

std::vector<std::vector<uint8_t>> NeutralCommandFrames(bool include_arm) {
  std::vector<std::vector<uint8_t>> out;
  uint8_t buf[proto::kMaxFrameSize];
  auto add = [&out, &buf](std::size_t n) { out.emplace_back(buf, buf + n); };

  add(EncodeHeartbeat(buf, sizeof(buf), 1, 0, 0));
  add(EncodeSteering(buf, sizeof(buf), 2, Uniform<SteeringArray>(0)));
  if (include_arm) {
    add(EncodeArm(buf, sizeof(buf), 3, Uniform<ArmArray>(0)));
  }
  add(EncodeGripper(buf, sizeof(buf), include_arm ? 4 : 3, proto::kGripperStop));
  return out;
}

CheckResult RunCommCheck(const std::string& port, int baud, double timeout_s, bool reset,
                         const SerialOpener& opener, bool include_arm) {
  CheckResult result;

  const std::shared_ptr<SerialIo> link = opener(port, baud);
  if (!link) {
    throw CommError("serial open failed: " + port);
  }

  // Deassert DTR (IO0) so ESP32 does not enter ROM bootloader.
  link->SetDtr(false);
  if (reset) {
    ResetEsp32(*link);
  }
  link->ResetInputBuffer();

  StreamFrameParser parser;

  const auto uplink = CollectFeedback(*link, parser, NowSeconds() + timeout_s, 1);
  if (uplink.empty()) {
    throw CommError("FB_STATE を受信できませんでした (" + DescribePort(port) + " @ " +
                    std::to_string(baud) + "bps)。"
                    "esp32dev_usbuart ビルドが書き込まれているか、"
                    "ポートとボーレートが正しいかを確認してください。");
  }
  result.steps.push_back({"uplink", uplink[0].Describe()});

  if (uplink[0].HasProtocolError()) {
    throw CommError(
        "FB_STATE に既にプロトコルエラーフラグが立っています。"
        "このフラグは再起動でしか消えないため、--reset（既定）付きで再実行してください。");
  }

  const std::string names =
      include_arm ? "CMD_HEARTBEAT, CMD_STEERING_ANGLE, CMD_ARM_ANGLE, CMD_GRIPPER"
                  : "CMD_HEARTBEAT, CMD_STEERING_ANGLE, CMD_GRIPPER";
  // Flush stale 10 Hz FB_STATE before sending neutral commands.
  link->ResetInputBuffer();
  parser.Clear();
  WriteAll(*link, NeutralCommandFrames(include_arm));
  const auto reply = CollectFeedback(*link, parser, NowSeconds() + timeout_s, 1);
  if (reply.empty()) {
    throw CommError(names + " を送ったあとの FB_STATE が返ってきませんでした。");
  }
  if (reply[0].HasProtocolError()) {
    throw CommError(names + " に対してプロトコルエラーフラグが立ちました (" +
                    reply[0].Describe() + ")。"
                    "フレーム長が ESP32 側と一致していない可能性があります。");
  }
  result.steps.push_back({"downlink", names + " -> " + reply[0].Describe()});

  // Send corrupted checksum frame to verify err_flag latches.
  uint8_t broken[proto::kMaxFrameSize];
  const std::size_t good_n = EncodeSteering(broken, sizeof(broken), 5, Uniform<SteeringArray>(0));
  broken[good_n - 1] ^= 0xFF;
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  link->ResetInputBuffer();
  parser.Clear();
  link->Write(broken, good_n);
  link->Flush();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  if (!WaitProtocolError(*link, parser, NowSeconds() + timeout_s)) {
    throw CommError(
        "意図的に壊したフレームでプロトコルエラーフラグが立ちませんでした。"
        "手順 2 の判定基準が機能していないため結果は採用できません。");
  }
  char flags[8];
  std::snprintf(flags, sizeof(flags), "0x%02X", proto::kFbErrorProtocol);
  result.steps.push_back(
      {"err_flag", std::string("corrupt frame -> error_flags |= ") + flags});

  // rxErrorCount_ persists until reboot; reset so subsequent hz_measure starts clean.
  if (reset) {
    ResetEsp32(*link);
    link->ResetInputBuffer();
    parser.Clear();
    result.note =
        "reset pulse を送り error_flags をクリアしました"
        "（実機の自動リセット配線は ✗ 未検証）";
  } else {
    result.note =
        "error_flags は ESP32 の再起動まで残ります。"
        "直後の計測が NG になる場合は --reset を付けて再実行してください";
  }

  return result;
}

}  // namespace umeonigiri_serial_bridge
