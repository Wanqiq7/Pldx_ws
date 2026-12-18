#include "foreground_tracker.hpp"
#include <gtest/gtest.h>

using namespace DBSCANCluster;

TEST(ForegroundTracker, MeasuresTranslatedCloudInLocalFrameAndRetainsLastRealHit)
{
  ForegroundTracker tracker;
  TrackSnapshot snapshot;
  for (int k = 0; k < 9; ++k) {
    std::vector<Eigen::Vector3f> points;
    for (int i = -3; i <= 3; ++i)
      for (int j = -2; j <= 2; ++j)
        points.emplace_back(12 + .1 * k + .06 * i, 1 + .06 * j, 2.08 + .3 * ((i + j + 6) % 2));
    snapshot = tracker.update(1, 1. + .1 * k, {10, 0, 2}, points);
    ASSERT_EQ(snapshot.tracks.size(), 1u);
  }
  const auto & hit = snapshot.tracks.front();
  EXPECT_TRUE(hit.confirmed);
  EXPECT_NEAR(hit.position.x(), 12.8, .1);
  EXPECT_NEAR(hit.velocity.x(), 1., .25);
  auto missed = tracker.update(1, 1.9, {10, 0, 2}, {});
  ASSERT_EQ(missed.tracks.size(), 1u);
  EXPECT_EQ(missed.tracks[0].id, hit.id);
  EXPECT_DOUBLE_EQ(missed.tracks[0].hit_stamp, 1.8);
  EXPECT_NEAR(missed.tracks[0].position.z(), hit.position.z(), 1e-4);
  EXPECT_FALSE(tracker.update(1, 1.85, {10, 0, 2}, {}).valid);
  EXPECT_TRUE(tracker.update(2, 1., {10, 0, 2}, {}).tracks.empty());
}

TEST(ForegroundTracker, MovingSensorDoesNotMoveStaticBoxOrCarryItsSpeedAcrossGaps)
{
  ForegroundTracker tracker;
  std::vector<Eigen::Vector3f> points;
  for (int i = -3; i <= 3; ++i)
    for (int j = -2; j <= 2; ++j)
      points.emplace_back(14 + .06 * i, 1 + .06 * j, .08 + .3 * ((i + j + 6) % 2));

  TrackSnapshot snapshot;
  for (int k = 0; k < 10; ++k) {
    snapshot = tracker.update(1, 1. + .1 * k, {10.f + .1f * k, 0, 0}, points);
    ASSERT_EQ(snapshot.tracks.size(), 1u);
    EXPECT_NEAR(snapshot.tracks.front().position.x(), 14., .05);
    EXPECT_LT(snapshot.tracks.front().velocity.norm(), .1);
  }
  EXPECT_TRUE(tracker.update(1, 2.5, {11, 0, 0}, {}).tracks.empty());
  EXPECT_FALSE(tracker.update(0, 2.6, {11, 0, 0}, points).valid);
}

TEST(ForegroundTracker, TwoPartialFacesOfOneCartRemainOneConservativeBox)
{
  ForegroundTracker tracker;
  for (int i = 0; i < 20; ++i) {
    std::vector<Eigen::Vector3f> hits;
    const float y = -4.f + .06f * i;
    for (float z : {.1f, .2f, .3f})
      for (int j = 0; j < 5; ++j) {
        hits.push_back({1.75f, y - .1f + .05f * j, z});
        hits.push_back({2.f + .05f * j, y + .25f, z});
      }
    auto snapshot = tracker.update(1, 1. + .05 * i, {.05f * i, 0, 0}, hits);
    ASSERT_EQ(snapshot.tracks.size(), 1u);
    if (i > 12) {
      EXPECT_NEAR(snapshot.tracks[0].velocity.y(), 1.2, .2);
      EXPECT_GE(snapshot.tracks[0].size.x(), .4);
    }
  }
}

TEST(ForegroundTracker, ChangingVisibleFaceDoesNotCreateAnApproachingAcceleration)
{
  ForegroundTracker tracker;
  TrackSnapshot tracks;
  for (int k = 0; k < 32; ++k) {
    std::vector<Eigen::Vector3f> points;
    if (k != 16 && k != 17) {
      const double offset = k < 20 ? -.1 : .1;
      for (int i = -3; i <= 3; ++i)
        for (int j = -2; j <= 2; ++j)
          points.emplace_back(
            2. + offset + .06 * i, -4. + .06 * k + offset + .06 * j, .08 + .3 * ((i + j + 6) % 2));
    }
    tracks = tracker.update(1, 1. + .05 * k, {.04f * k, 0, 0}, points);
    ASSERT_EQ(tracks.tracks.size(), 1u);
    if (k >= 20) {
      EXPECT_NEAR(tracks.tracks[0].velocity.x(), 0., .35);
      EXPECT_NEAR(tracks.tracks[0].velocity.y(), 1.2, .35);
    }
  }
}
