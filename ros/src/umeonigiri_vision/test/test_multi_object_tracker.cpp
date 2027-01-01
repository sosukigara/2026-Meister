#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "umeonigiri_vision/multi_object_tracker.hpp"

namespace umeonigiri_vision
{
namespace
{

TEST(MultiObjectTrackerTest, SuppressesSingleFrameFalsePositiveAndConfirmsPersistentObject)
{
  TrackerConfig cfg{};
  cfg.min_hits = 2;
  cfg.max_missed = 2;
  MultiObjectTracker tracker(cfg);

  // Frame 1: persistent object (class 0) + single-frame noise (class 5)
  auto out1 = tracker.Update({
    {100.0F, 100.0F, 200.0F, 200.0F, 0.75F, 0},
    {300.0F, 300.0F, 350.0F, 350.0F, 0.35F, 5},
  });
  EXPECT_TRUE(out1.empty());

  // Frame 2: object persists
  auto out2 = tracker.Update({
    {104.0F, 102.0F, 204.0F, 202.0F, 0.80F, 0},
  });
  ASSERT_EQ(out2.size(), 1U);
  EXPECT_EQ(out2[0].class_id, 0);
  const uint64_t stable_id = out2[0].track_id;

  // Frame 3: held during brief dropout (max_missed=2)
  auto out3 = tracker.Update({});
  ASSERT_EQ(out3.size(), 1U);
  EXPECT_EQ(out3[0].track_id, stable_id);
  EXPECT_EQ(out3[0].missed, 1);

  // Frame 4: same track ID retained on re-detection
  auto out4 = tracker.Update({
    {110.0F, 105.0F, 210.0F, 205.0F, 0.82F, 0},
  });
  ASSERT_EQ(out4.size(), 1U);
  EXPECT_EQ(out4[0].track_id, stable_id);
  EXPECT_EQ(out4[0].missed, 0);
}

TEST(MultiObjectTrackerTest, DropsTrackAfterMaxMissedFrames)
{
  TrackerConfig cfg{};
  cfg.min_hits = 1;
  cfg.max_missed = 2;
  MultiObjectTracker tracker(cfg);

  ASSERT_EQ(tracker.Update({{10.0F, 10.0F, 50.0F, 50.0F, 0.9F, 1}}).size(), 1U);
  EXPECT_EQ(tracker.Update({}).size(), 1U);  // missed=1
  EXPECT_EQ(tracker.Update({}).size(), 1U);  // missed=2
  EXPECT_TRUE(tracker.Update({}).empty());   // missed=3 -> dropped
}

TEST(MultiObjectTrackerTest, IgnoresNaNAndDegenerateBoxes)
{
  TrackerConfig cfg{};
  cfg.min_hits = 1;
  MultiObjectTracker tracker(cfg);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  auto out = tracker.Update({
    {nan, 10.0F, 50.0F, 50.0F, 0.9F, 0},
    {10.0F, 10.0F, 50.0F, 50.0F, nan, 1},
    {50.0F, 10.0F, 10.0F, 50.0F, 0.9F, 2},
    {10.0F, 10.0F, 50.0F, 50.0F, 0.9F, 3},
  });
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].class_id, 3);
  EXPECT_TRUE(std::isfinite(out[0].score));
}

TEST(MultiObjectTrackerTest, PromotesPersistentLowScoreObjectAfterTemporalConsensus)
{
  TrackerConfig cfg{};
  cfg.min_hits = 2;
  cfg.max_missed = 4;
  cfg.high_score_thres = 0.35F;
  cfg.low_spawn_thres = 0.22F;
  cfg.low_score_min_hits = 4;
  MultiObjectTracker tracker(cfg);

  // Faint small object (score 0.26) persisting at the same spot for 4 consecutive frames
  const TrackInputBox faint{100.0F, 100.0F, 120.0F, 120.0F, 0.26F, 39};
  EXPECT_TRUE(tracker.Update({faint}).empty());  // hit 1
  EXPECT_TRUE(tracker.Update({faint}).empty());  // hit 2 (still unconfirmed)
  EXPECT_TRUE(tracker.Update({faint}).empty());  // hit 3 (still unconfirmed)
  auto out4 = tracker.Update({faint});           // hit 4 -> promoted!
  ASSERT_EQ(out4.size(), 1U);
  EXPECT_EQ(out4[0].class_id, 39);
}

TEST(MultiObjectTrackerTest, RejectsFlickeringLowScoreNoiseImmediatelyOnMiss)
{
  TrackerConfig cfg{};
  cfg.min_hits = 2;
  cfg.max_missed = 4;
  cfg.high_score_thres = 0.35F;
  cfg.low_spawn_thres = 0.22F;
  cfg.low_score_min_hits = 4;
  MultiObjectTracker tracker(cfg);

  const TrackInputBox noise{200.0F, 150.0F, 220.0F, 170.0F, 0.25F, 64};
  EXPECT_TRUE(tracker.Update({noise}).empty());  // hit 1
  EXPECT_TRUE(tracker.Update({noise}).empty());  // hit 2
  EXPECT_TRUE(tracker.Update({}).empty());       // missed -> dropped immediately!
  EXPECT_TRUE(tracker.Update({noise}).empty());  // restarts at hit 1
  EXPECT_TRUE(tracker.Update({noise}).empty());  // hit 2 -> still not emitted
}

TEST(MultiObjectTrackerTest, EnforcesLowScoreConsensusEvenWhenMinHitsIsOne)
{
  TrackerConfig cfg{};
  cfg.min_hits = 1;
  cfg.max_missed = 4;
  cfg.high_score_thres = 0.35F;
  cfg.low_spawn_thres = 0.22F;
  cfg.low_score_min_hits = 4;
  MultiObjectTracker tracker(cfg);

  // Score 0.17 (below low_spawn_thres) must never be emitted.
  const TrackInputBox garbage{10.0F, 10.0F, 40.0F, 40.0F, 0.17F, 63};
  // Score 0.26 (between low_spawn_thres and high_score_thres) needs 4 consecutive hits.
  const TrackInputBox faint{100.0F, 100.0F, 140.0F, 140.0F, 0.26F, 39};
  EXPECT_TRUE(tracker.Update({garbage, faint}).empty());
  EXPECT_TRUE(tracker.Update({garbage, faint}).empty());
  EXPECT_TRUE(tracker.Update({garbage, faint}).empty());
  auto out4 = tracker.Update({garbage, faint});
  ASSERT_EQ(out4.size(), 1U);
  EXPECT_EQ(out4[0].class_id, 39);
}

TEST(MultiObjectTrackerTest, PreventsClassFlickerAndKeepsTrackIdOnSingleFrameMislabel)
{
  TrackerConfig cfg{};
  cfg.min_hits = 1;
  cfg.max_missed = 2;
  cfg.cross_class_match_iou = 0.65F;
  cfg.class_vote_decay = 0.75F;
  cfg.class_switch_margin = 0.15F;
  MultiObjectTracker tracker(cfg);

  auto out1 = tracker.Update({{100.0F, 100.0F, 200.0F, 200.0F, 0.80F, 62}});
  ASSERT_EQ(out1.size(), 1U);
  const uint64_t id = out1[0].track_id;
  EXPECT_EQ(out1[0].class_id, 62);

  auto out2 = tracker.Update({{101.0F, 100.0F, 201.0F, 200.0F, 0.82F, 62}});
  ASSERT_EQ(out2.size(), 1U);
  EXPECT_EQ(out2[0].track_id, id);

  // Single-frame misclassification (63 = laptop) at the exact same location
  auto out3 = tracker.Update({{100.0F, 100.0F, 200.0F, 200.0F, 0.70F, 63}});
  ASSERT_EQ(out3.size(), 1U);
  EXPECT_EQ(out3[0].track_id, id);
  EXPECT_EQ(out3[0].class_id, 62);  // Kept stable by vote hysteresis!
}

TEST(MultiObjectTrackerTest, SwitchesClassAfterSustainedEvidence)
{
  TrackerConfig cfg{};
  cfg.min_hits = 1;
  cfg.cross_class_match_iou = 0.65F;
  cfg.class_vote_decay = 0.50F;
  cfg.class_switch_margin = 0.15F;
  MultiObjectTracker tracker(cfg);

  auto out = tracker.Update({{50.0F, 50.0F, 150.0F, 150.0F, 0.60F, 62}});
  const uint64_t id = out[0].track_id;
  for (int i = 0; i < 4; ++i) {
    out = tracker.Update({{50.0F, 50.0F, 150.0F, 150.0F, 0.85F, 63}});
  }
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].track_id, id);
  EXPECT_EQ(out[0].class_id, 63);
}

TEST(MultiObjectTrackerTest, AdaptiveSmoothingDampsStaticJitter)
{
  TrackerConfig cfg{};
  cfg.min_hits = 1;
  cfg.alpha = 0.70F;
  cfg.min_alpha = 0.20F;
  cfg.jitter_deadzone_px = 6.0F;
  cfg.adaptive_smoothing = true;
  MultiObjectTracker tracker(cfg);

  auto out1 = tracker.Update({{100.0F, 100.0F, 200.0F, 200.0F, 0.90F, 0}});
  ASSERT_EQ(out1.size(), 1U);
  // Tiny 2px jitter should move far less than 0.70 * 2 = 1.4px
  auto out2 = tracker.Update({{102.0F, 100.0F, 202.0F, 200.0F, 0.90F, 0}});
  ASSERT_EQ(out2.size(), 1U);
  EXPECT_LT(out2[0].x0 - 100.0F, 0.90F);
}

TEST(MultiObjectTrackerTest, DecaysScoreOnMissedFramesAndRespectsMaxEmitMissed)
{
  TrackerConfig cfg{};
  cfg.min_hits = 1;
  cfg.max_missed = 4;
  cfg.missed_score_decay = 0.50F;
  cfg.max_emit_missed = 1;
  MultiObjectTracker tracker(cfg);

  auto out1 = tracker.Update({{10.0F, 10.0F, 60.0F, 60.0F, 0.80F, 0}});
  ASSERT_EQ(out1.size(), 1U);
  auto out2 = tracker.Update({});  // missed=1 -> emitted with decayed score
  ASSERT_EQ(out2.size(), 1U);
  EXPECT_NEAR(out2[0].score, 0.40F, 1e-3F);
  EXPECT_TRUE(tracker.Update({}).empty());  // missed=2 > max_emit_missed=1 -> hidden
  // Track still alive internally until max_missed=4, re-acquires same ID!
  auto out4 = tracker.Update({{10.0F, 10.0F, 60.0F, 60.0F, 0.80F, 0}});
  ASSERT_EQ(out4.size(), 1U);
  EXPECT_EQ(out4[0].track_id, out1[0].track_id);
}
TEST(MultiObjectTrackerTest, LoweringHighThresholdAlsoBoundsLowScoreSpawns)
{
  TrackerConfig cfg;
  cfg.min_hits = 1;
  cfg.low_score_min_hits = 1;
  cfg.low_spawn_thres = 0.22F;
  MultiObjectTracker tracker(cfg);
  tracker.SetHighScoreThreshold(0.15F);
  const auto tracks = tracker.Update({TrackInputBox{0, 0, 10, 10, 0.18F, 1}});
  ASSERT_EQ(tracks.size(), 1u);
  EXPECT_EQ(tracks.front().class_id, 1);
}

}  // namespace
}  // namespace umeonigiri_vision
