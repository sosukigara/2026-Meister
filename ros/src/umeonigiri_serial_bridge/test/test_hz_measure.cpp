#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "fake_esp32.hpp"
#include "umeonigiri_serial_bridge/feedback_hz_measure.hpp"
#include "umeonigiri_serial_bridge/stream_parser.hpp"

namespace msb = umeonigiri_serial_bridge;
namespace proto = meister::proto;

namespace {

class ScriptedEsp32 final : public msb::SerialIo {
 public:
  explicit ScriptedEsp32(std::vector<std::vector<uint8_t>> chunks,
                         std::vector<int> delays_ms = {})
      : chunks_(std::move(chunks)), delays_ms_(std::move(delays_ms)) {}

  std::size_t Read(uint8_t* out, std::size_t max, int) override {
    if (buf_.empty() && !chunks_.empty()) {
      const auto chunk = chunks_.front();
      chunks_.erase(chunks_.begin());
      if (!delays_ms_.empty()) {
        const int delay_ms = delays_ms_.front();
        delays_ms_.erase(delays_ms_.begin());
        if (delay_ms > 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
        }
      }
      buf_.insert(buf_.end(), chunk.begin(), chunk.end());
    }
    const std::size_t n = std::min(max, buf_.size());
    std::copy(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(n), out);
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(n));
    return n;
  }

  void Write(const uint8_t* data, std::size_t len) override {
    written_.insert(written_.end(), data, data + len);
  }

  void Flush() override {}

  void ResetInputBuffer() override { buf_.clear(); }

  void SetDtr(bool) override {}

  void SetRts(bool) override {}

  const std::vector<uint8_t>& written() const { return written_; }

 private:
  std::vector<std::vector<uint8_t>> chunks_;
  std::vector<int> delays_ms_;
  std::vector<uint8_t> buf_;
  std::vector<uint8_t> written_;
};

std::vector<uint8_t> StateFrame(uint8_t error_flags) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeState(buf, sizeof(buf), 0, 0, error_flags);
  return {buf, buf + n};
}

std::vector<uint8_t> ImuFrame(int16_t yaw_tenths) {
  uint8_t buf[proto::kMaxFrameSize];
  const auto n = proto::EncodeImu(buf, sizeof(buf), 0, yaw_tenths, 0xFF);
  return {buf, buf + n};
}

std::vector<uint8_t> Repeat(const std::vector<uint8_t>& frame, int times) {
  std::vector<uint8_t> out;
  for (int i = 0; i < times; ++i) {
    out.insert(out.end(), frame.begin(), frame.end());
  }
  return out;
}

msb::SerialOpener Opener(msb::SerialIo* esp) {
  return [esp](const std::string&, int) -> std::shared_ptr<msb::SerialIo> {
    return msb::test::NonOwning(esp);
  };
}

constexpr double kDurationS = 0.15;

}  // namespace

TEST(FeedbackHz, CountsEveryFrameWithoutLoss) {
  ScriptedEsp32 esp({Repeat(StateFrame(0), 20)});
  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, kDurationS, false, false,
                                        Opener(&esp));
  EXPECT_EQ(m.frames, 20);
  EXPECT_EQ(m.LostFrames(), 0);
  EXPECT_EQ(m.protocol_errors, 0);
  EXPECT_EQ(m.commands_sent, 0);
}

TEST(FeedbackHz, CountsProtocolErrorFlagFrames) {
  ScriptedEsp32 esp({Repeat(StateFrame(0), 10), StateFrame(proto::kFbErrorProtocol)});
  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, kDurationS, false, false,
                                        Opener(&esp));
  EXPECT_EQ(m.frames, 11);
  EXPECT_EQ(m.protocol_errors, 1);
}

TEST(FeedbackHz, DetectsFrameDroppedOnTheWire) {
  auto corrupt = StateFrame(0);
  corrupt.back() ^= 0xFF;
  auto stream = Repeat(StateFrame(0), 10);
  stream.insert(stream.end(), corrupt.begin(), corrupt.end());

  ScriptedEsp32 esp({stream});
  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, kDurationS, false, false,
                                        Opener(&esp));
  EXPECT_EQ(m.frames, 10);
  EXPECT_EQ(m.LostFrames(), 1);
}

TEST(FeedbackHz, SendsNeutralCommandsWhenRequested) {
  ScriptedEsp32 esp({Repeat(StateFrame(0), 20)});
  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, kDurationS,
                                        /*with_commands=*/true, false, Opener(&esp));
  EXPECT_GE(m.commands_sent, 1);

  msb::StreamFrameParser parser;
  std::vector<proto::Frame> frames;
  parser.Feed(esp.written().data(), esp.written().size(), &frames);
  ASSERT_FALSE(frames.empty());
  for (const auto& frame : frames) {
    if (frame.type == proto::kCmdSteeringAngle) {
      for (std::size_t ch = 0; ch < proto::kNumSteeringServos; ++ch) {
        EXPECT_EQ(proto::FrameGetInt16(frame, ch * 2), 0);
      }
    }
  }
}

TEST(FeedbackHz, ReportsGapStatistics) {
  ScriptedEsp32 esp({Repeat(StateFrame(0), 20)});
  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, kDurationS, false, false,
                                        Opener(&esp));
  ASSERT_EQ(m.frames, 20);
  EXPECT_GT(m.measured_hz, 0.0);
  EXPECT_GE(m.max_ms, m.p95_ms);
  EXPECT_GE(m.p95_ms, m.mean_ms);
}

TEST(FeedbackHz, DoesNotCountImuFramesAsLost) {
  auto stream = Repeat(StateFrame(0), 10);
  const auto imu = ImuFrame(900);
  for (int i = 0; i < 5; ++i) {
    stream.insert(stream.end(), imu.begin(), imu.end());
  }

  ScriptedEsp32 esp({stream});
  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, kDurationS,
                                        /*with_commands=*/false, /*reset=*/false,
                                        Opener(&esp));
  EXPECT_EQ(m.frames, 10);
  EXPECT_EQ(m.LostFrames(), 0);
}

TEST(FeedbackHz, P95ExcludesSingleOutlierGap) {
  std::vector<std::vector<uint8_t>> chunks;
  std::vector<int> delays;
  for (int i = 0; i < 21; ++i) {
    chunks.push_back(StateFrame(0));
    delays.push_back(i == 20 ? 50 : 0);
  }
  ScriptedEsp32 esp(std::move(chunks), std::move(delays));
  const auto m = msb::MeasureFeedbackHz("fake", msb::kDefaultBaud, 0.20, false, false,
                                        Opener(&esp));
  ASSERT_EQ(m.frames, 21);
  EXPECT_GT(m.max_ms, 30.0);
  EXPECT_LT(m.p95_ms, m.max_ms * 0.5);
}
