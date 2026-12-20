#include "dbscan_cluster.hpp"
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
  EXPECT_DOUBLE_EQ(missed.tracks[0].hitStamp, 1.8);
  EXPECT_NEAR(missed.tracks[0].position.z(), hit.position.z(), 1e-4);
  EXPECT_FALSE(tracker.update(1, 1.85, {10, 0, 2}, {}).valid);
  // Continued scans can briefly miss a moving obstacle without refreshing its hit stamp.
  for (int k = 20; k <= 22; ++k) {
    const auto coasted = tracker.update(1, .1 * k, {10, 0, 2}, {});
    ASSERT_EQ(coasted.tracks.size(), 1u);
    EXPECT_DOUBLE_EQ(coasted.tracks[0].hitStamp, 1.8);
  }
  EXPECT_TRUE(tracker.update(1, 2.3, {10, 0, 2}, {}).tracks.empty());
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

TEST(ForegroundTracker, ExcludesOversizeWallFragment)
{
  ForegroundTracker tracker;
  std::vector<Eigen::Vector3f> points;
  for (int i = -14; i <= 14; ++i) {
    for (int j = 0; j <= 3; ++j) {
      points.emplace_back(4.f + .06f * i, 1.f, .08f + .08f * j);
    }
  }
  const auto snapshot = tracker.update(1, 1., {0, 0, 0}, points);
  ASSERT_TRUE(snapshot.valid);
  EXPECT_TRUE(snapshot.tracks.empty());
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

TEST(ClusterBox, AsymmetricFacesStayInsideWhenLongestSpanIsNotPrincipalAxis)
{
  ClusterConfig config;
  config.cluster_tolerance = .72f;
  config.min_cluster_size = 4;
  config.dbscan_min_points = 3;
  DBSCANClusterAlg cluster;
  cluster.configure(config);
  for (float angle : {0.f, .37f, 1.57f, 2.1f}) {
    for (float side : {-1.f, 1.f}) {
      const Eigen::Rotation2Df rotation(angle);
      auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      auto add = [&](float x, float y, float z) {
        const Eigen::Vector2f q = rotation * Eigen::Vector2f(side * x, y);
        cloud->emplace_back(2.f + q.x(), q.y(), z);
      };
      // Six samples on one face and two opposite. Mean offset is 8 cm,
      // but both pairs of XY extrema are symmetric about (2, 0).
      for (int i = 0; i < 6; ++i)
        add(.2f, 0.f, .2f + .06f * i);
      add(-.2f, 0.f, .2f);
      add(-.2f, 0.f, .3f);
      add(0.f, .25f, .2f);
      add(0.f, -.25f, .2f);
      std::vector<Detected_Obj> boxes;
      cluster.processCloud(cloud, boxes);
      ASSERT_EQ(boxes.size(), 1u);
      const auto & box = boxes.front();
      ASSERT_EQ(box.pointCount, 10);
      EXPECT_NEAR(box.centroid.x(), 2.f, 1e-5f);
      EXPECT_NEAR(box.centroid.y(), 0.f, 1e-5f);
      EXPECT_NEAR(box.size.x(), .5f, 1e-5f);
      EXPECT_NEAR(box.size.y(), .4f, 1e-5f);
      const Eigen::Matrix3f basis = box.orientation.toRotationMatrix();
      EXPECT_NEAR(basis.determinant(), 1.f, 1e-5f);
      for (const auto & point : *cloud) {
        const Eigen::Vector3f local = basis.transpose() * (point.getVector3fMap() - box.centroid);
        EXPECT_LE((local.cwiseAbs() - box.size * .5f).maxCoeff(), 1e-5f);
      }
    }
  }
}

TEST(ForegroundTracker, ProcessingGapDropsStateWithoutReusingIdentityInSameGeneration)
{
  ForegroundTracker tracker;
  std::vector<Eigen::Vector3f> hits;
  for (float x : {2.f, 4.f})
    for (int i = 0; i < 12; ++i)
      hits.emplace_back(x + .06f * (i % 4), .06f * (i / 4), .1f + .1f * (i % 2));
  TrackSnapshot before;
  for (int k = 0; k < 5; ++k) {
    before = tracker.update(2, 1. + .05 * k, Eigen::Vector3f::Zero(), hits);
    ASSERT_EQ(before.tracks.size(), 2u);
    ASSERT_EQ(before.sequence, k + 1u);
  }
  const int lastId = std::max(before.tracks[0].id, before.tracks[1].id);
  hits.resize(12);
  auto after = tracker.update(2, 1.55, Eigen::Vector3f::Zero(), hits);
  EXPECT_EQ(after.generation, 2u);
  EXPECT_EQ(after.sequence, 6u);
  ASSERT_EQ(after.tracks.size(), 1u);
  EXPECT_GT(after.tracks.front().id, lastId);
  EXPECT_DOUBLE_EQ(after.tracks.front().firstHit, 1.55);
  auto empty = tracker.update(2, 2., Eigen::Vector3f::Zero(), {});
  EXPECT_EQ(empty.sequence, 7u);
  EXPECT_TRUE(empty.tracks.empty());
  auto again = tracker.update(2, 2.05, Eigen::Vector3f::Zero(), hits);
  ASSERT_EQ(again.tracks.size(), 1u);
  EXPECT_GT(again.tracks.front().id, after.tracks.front().id);
  auto restarted = tracker.update(3, .1, Eigen::Vector3f::Zero(), hits);
  ASSERT_EQ(restarted.tracks.size(), 1u);
  EXPECT_EQ(restarted.generation, 3u);
  EXPECT_EQ(restarted.sequence, 1u);
  EXPECT_EQ(restarted.tracks.front().id, 0);
}
