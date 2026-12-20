#include "rog_map/rog_map.h"
#include "rog_map_ros/foreground_observation.hpp"
#include <gtest/gtest.h>

TEST(CurrentHits, OldOccupiedColumnWithoutFreshReturnsDoesNotMoveTheTarget)
{
  std::vector<rog_map::CellData> cells(4);
  cells[0].terrain = rog_map::TerrainType::SLOPE;
  cells[0].ground_z = 1.0;
  std::vector<uint8_t> mask{0, 1, 1, 0};
  std::vector<Eigen::Vector3f> points{{.1f, .1f, 1.3f}, {1.2f, .1f, 1.01f}, {1.2f, .1f, 1.4f}};
  auto obs =
    rog_map::currentHits(points, cells, mask, Eigen::Vector2i::Zero(), 2, 1., .06, 1.2, {0, 0, 1.25});
  ASSERT_EQ(obs.hits.size(), 1u);
  EXPECT_NEAR(obs.hits[0].z(), 1.4, 1.e-5);
  EXPECT_TRUE(rog_map::currentHits({}, cells, mask, Eigen::Vector2i::Zero(), 2, 1., .06, 1.2, {0, 0, 1.25})
      .hits.empty());
}

namespace rog_map {
namespace {
constexpr int size = 201;
constexpr double resolution = .05;

class CurrentHitColumns : public ::testing::Test
{
protected:
  std::vector<CellData> cells = std::vector<CellData>(size * size);
  std::vector<uint8_t> mask = std::vector<uint8_t>(size * size);
  Eigen::Vector2i minimum{-22, -22};

  int index(int x, int y) const { return (y - minimum.y()) * size + x - minimum.x(); }

  ForegroundObservation read(const Eigen::Vector3f & point)
  {
    return currentHits({point}, cells, mask, minimum, size, resolution, .06, 1.2, {0, 0, .25});
  }

  void check(const Eigen::Vector3f & point, int x, int y)
  {
    SCOPED_TRACE(::testing::Message() << "point " << point.transpose() << " expected global " << x << ","
                                      << y << " minimum " << minimum.transpose());
    const int id = index(x, y);
    mask[id] = 1;
    cells[id].occupied_z_min_abs = 0.f;
    const auto result = read(point);
    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.hits.size(), 1u);
    if (result.hits.size() == 1u)
      EXPECT_EQ(result.hits.front(), point);
    mask[id] = 0;
    for (int neighbor : {id - 1, id - size}) {
      mask[neighbor] = 1;
      cells[neighbor].occupied_z_min_abs = 0.f;
      EXPECT_TRUE(read(point).hits.empty()) << "read neighbor " << neighbor;
      mask[neighbor] = 0;
    }
  }
};

TEST_F(CurrentHitColumns, WindowMotionPreservesGlobalColumn)
{
  for (int m : {-23, -22, -21, -20, -21, -22, -23}) {
    minimum = {m, -22};
    check({2.25f, .125f, .25f}, 45, 2);
    minimum = {-22, m};
    check({.125f, 2.25f, .25f}, 2, 45);
    minimum = {m, m};
    check({2.25f, 2.25f, .25f}, 45, 45);
  }
}

TEST_F(CurrentHitColumns, Binary32ProductsAndNegativeFractions)
{
  check({-.15f, .125f, .25f}, -3, 2);
  check({-.1f, .125f, .25f}, -2, 2);
  check({-.01f, .125f, .25f}, -1, 2);
  check({0, .125f, .25f}, 0, 2);
  check({.35f, .125f, .25f}, 7, 2);
  check({std::nextafterf(2.25f, -INFINITY), .125f, .25f}, 44, 2);
  check({2.25f, .125f, .25f}, 45, 2);
  check({std::nextafterf(2.25f, INFINITY), .125f, .25f}, 45, 2);
  minimum.x() = -100;
  check({std::nextafterf(-2.25f, -INFINITY), .125f, .25f}, -46, 2);
  check({-2.25f, .125f, .25f}, -45, 2);
  check({std::nextafterf(-2.25f, INFINITY), .125f, .25f}, -45, 2);
}

TEST(CurrentHits, RectangularViewIncludesLowerEdgesWithoutWrapping)
{
  std::vector<CellData> cells(15);
  std::vector<uint8_t> mask(15, 1);
  const auto read = [&](float x, float y) {
    return currentHits({{x, y, .25f}}, cells, mask, {-2, -1}, 5, 1., .06, 1.2, {0, 0, .25});
  };
  EXPECT_EQ(read(-2, -1).hits.size(), 1u);
  EXPECT_EQ(read(std::nextafterf(3.f, 0.f), std::nextafterf(2.f, 0.f)).hits.size(), 1u);
  EXPECT_FALSE(read(3, 0).valid);
  EXPECT_FALSE(read(0, 2).valid);
  EXPECT_FALSE(read(std::nextafterf(-2.f, -INFINITY), 0).valid);
  EXPECT_FALSE(read(0, std::nextafterf(-1.f, -INFINITY)).valid);
  mask.assign(15, 0);
  mask[5] = 1;
  EXPECT_EQ(read(-2, 0).hits.size(), 1u);
  EXPECT_TRUE(read(3, -1).hits.empty());
  EXPECT_TRUE(read(2, -1).hits.empty());
}

TEST(CurrentHits, InvalidGeometryAndUnsafeConversionsDoNotProvideCoverage)
{
  std::vector<CellData> cells(15);
  std::vector<uint8_t> mask(15, 1);
  const auto read = [&](int width,
                      double r,
                      Eigen::Vector3f point = {0, 0, .25},
                      Eigen::Vector3f sensor = {0, 0, 0},
                      Eigen::Vector2i min = {-2, -1}) {
    return currentHits({point}, cells, mask, min, width, r, .06, 1.2, sensor);
  };
  for (int w : {-1, 0, 4, 16})
    EXPECT_FALSE(read(w, 1.).valid);
  for (double r : {0.,
         -1.,
         std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::quiet_NaN(),
         std::numeric_limits<double>::denorm_min(),
         1e-40,
         std::numeric_limits<double>::max()})
    EXPECT_FALSE(read(5, r).valid);
  for (float v : {NAN, INFINITY, -INFINITY}) {
    EXPECT_FALSE(read(5, 1., {v, 0, 0}).valid);
    EXPECT_FALSE(read(5, 1., {0, v, 0}).valid);
    EXPECT_FALSE(read(5, 1., {0, 0, v}).valid);
    EXPECT_FALSE(read(5, 1., {0, 0, 0}, {0, v, 0}).valid);
  }
  EXPECT_FALSE(read(5, .05, {std::numeric_limits<float>::max(), 0, 0}).valid);
  EXPECT_FALSE(read(5, 1., {0, 0x1p31f, 0}, {0, 0, 0}, {0, std::numeric_limits<int>::max()}).valid);
  EXPECT_FALSE(read(5, 1., {-0x1.000002p31f, 0, 0}).valid);
  EXPECT_TRUE(read(5, 1., {-0x1p31f, 0, 0}, {0, 0, 0}, {std::numeric_limits<int>::min(), 0}).valid);
  mask.pop_back();
  EXPECT_FALSE(read(5, 1.).valid);
  mask.clear();
  cells.clear();
  EXPECT_FALSE(read(5, 1.).valid);
}

TEST_F(CurrentHitColumns, GroundSearchAndOccupiedFallbackUseTheSelectedColumn)
{
  mask[index(44, 2)] = mask[index(45, 2)] = 1;
  const auto compare = [&] {
    EXPECT_EQ(read({2.25f, .125f, .25f}).hits.size(), 1u);
    EXPECT_TRUE(read({2.225f, .125f, .25f}).hits.empty());
  };
  auto & left = cells[index(43, 2)];
  auto & right = cells[index(46, 2)];
  left.terrain = TerrainType::FLAT_GROUND;
  left.ground_z = .24f;
  right.terrain = TerrainType::SLOPE;
  right.ground_z = 0.f;
  compare();
  left = right = CellData{};
  cells[index(44, 2)].occupied_z_min_abs = .24f;
  cells[index(45, 2)].occupied_z_min_abs = 0.f;
  compare();
  cells[index(45, 2)].occupied_z_min_abs = .24f;
  auto & floor = cells[index(50, 2)];
  floor.terrain = TerrainType::TUNNEL;
  floor.ground_z = 0.f;
  EXPECT_EQ(read({2.25f, .125f, .25f}).hits.size(), 1u);
  cells[index(51, 2)] = floor;
  floor = CellData{};
  EXPECT_TRUE(read({2.25f, .125f, .25f}).hits.empty());
}

TEST_F(CurrentHitColumns, SectorCoveragePrecedesMaskAndHeightFiltering)
{
  const std::vector<Eigen::Vector3f> points{{2.25f, 0, .25f}, {4, 0, 0}, {12, 0, .25f}};
  const auto coverage = currentHits(points, cells, mask, minimum, size, resolution, .06, 1.2, {0, 0, .25});
  EXPECT_TRUE(coverage.valid);
  EXPECT_TRUE(coverage.hits.empty());
  EXPECT_FLOAT_EQ(coverage.nearReturn[0], 2.25f);
  EXPECT_FLOAT_EQ(coverage.range[0], 4.f);
  mask[index(45, 0)] = 1;
  cells[index(45, 0)].occupied_z_min_abs = 0.f;
  const auto heights =
    currentHits({{2.25f, 0, .124f}, {2.25f, 0, .125f}, {2.25f, 0, .5f}, {2.25f, 0, .501f}},
      cells,
      mask,
      minimum,
      size,
      resolution,
      .125,
      .5,
      {0, 0, .25});
  ASSERT_EQ(heights.hits.size(), 2u);
  EXPECT_EQ(heights.hits.front().z(), .125f);
  EXPECT_EQ(heights.hits.back().z(), .5f);
}

TEST_F(CurrentHitColumns, DirtySlidingViewMatchesFullProjectionAcrossRingSeam)
{
  ProjectionLayer incremental;
  ProjectionLayerConfig config;
  config.hysteresis_en = config.mask_filter_en = false;
  int step = 0;
  for (int m : {-23, -22, -21, -20, -21, -22, -23}) {
    SCOPED_TRACE(m);
    minimum = {m, -22};
    // Alternate occupancy between the last and first physical ring slots.
    const int seam = 100 + step % 2;
    const auto scan = [&](int x, int y, ColumnVerticalProfile & profile) {
      if (y + minimum.y() != 2 || (x + m != 45 && x + m != seam))
        return;
      profile.num_runs = 1;
      profile.observed_count = profile.occupied_count = 7;
      profile.runs[0].z_min_exact = profile.occupied_z_min_abs = 0.f;
      profile.runs[0].z_max_exact = profile.occupied_z_max_abs = .3f;
    };
    const Eigen::Vector2d origin = (minimum.cast<double>().array() + .5) * resolution - .5 * resolution;
    auto slide = incremental.syncSlidingWindow(size, size, resolution, minimum, origin, config);
    ASSERT_EQ(slide.full_refresh_required, step == 0);
    const double now = ++step;
    if (slide.full_refresh_required) {
      incremental.updateFullTerrain3D(size, size, resolution, origin, now, config, scan);
    } else {
      ASSERT_TRUE(slide.window_moved);
      slide.dirty_columns.push_back(index(100, 2));
      slide.dirty_columns.push_back(index(101, 2));
      incremental.updateDirtyTerrain3D(
        size, size, resolution, origin, now, config, scan, slide.dirty_columns, false);
    }
    ProjectionLayer reference;
    reference.syncSlidingWindow(size, size, resolution, minimum, origin, config);
    reference.updateFullTerrain3D(size, size, resolution, origin, now, config, scan);
    EXPECT_EQ(incremental.mask(), reference.mask());
    const auto & view = incremental.cells();
    for (size_t i = 0; i < view.size(); ++i) {
      ASSERT_EQ(view[i].raw_type, reference.cells()[i].raw_type) << i;
      ASSERT_EQ(view[i].raw_terrain, reference.cells()[i].raw_terrain) << i;
      mask[i] = view[i].raw_type == CellType::OCCUPIED && view[i].raw_terrain == TerrainType::OBSTACLE;
    }
    const auto hits = currentHits(
      {{2.225f, .125f, .25f}, {2.25f, .125f, .25f}, {5.025f, .125f, .25f}, {5.075f, .125f, .25f}},
      view,
      mask,
      minimum,
      size,
      resolution,
      .06,
      1.2,
      {0, 0, .25});
    ASSERT_EQ(hits.hits.size(), 2u);
    EXPECT_EQ(hits.hits[0].x(), 2.25f);
    EXPECT_EQ(hits.hits[1].x(), seam == 100 ? 5.025f : 5.075f);
  }
}

class LiveColumnMap : public ROGMap
{
public:
  LiveColumnMap()
  {
    cfg_.resolution = cfg_.inflation_resolution = resolution;
    cfg_.fix_map_origin = Vec3f::Zero();
    cfg_.map_size_d = cfg_.local_update_box_d = Vec3f(10., 10., 1.5);
    cfg_.map_sliding_thresh = .01;
    cfg_.virtual_ground_height = -1.2;
    cfg_.virtual_ceil_height = 1.8;
    cfg_.raycasting_en = true;
    cfg_.batch_update_size = 1;
    cfg_.point_filt_num = 1;
    cfg_.raycast_range_min = .03;
    cfg_.raycast_range_max = 10.;
    cfg_.sqr_raycast_range_min = .03 * .03;
    cfg_.sqr_raycast_range_max = 100.;
    const auto logit = [](float p) {
      return std::log(p / (1.f - p));
    };
    cfg_.l_hit = logit(cfg_.p_hit = .90f);
    cfg_.l_miss = logit(cfg_.p_miss = .45f);
    cfg_.l_min = logit(cfg_.p_min = .12f);
    cfg_.l_max = logit(cfg_.p_max = .97f);
    cfg_.l_occ = logit(cfg_.p_occ = .85f);
    cfg_.l_free = logit(cfg_.p_free = .499f);
    cfg_.prior_map_enable = false;
    cfg_.unknown_as_occupied = false;
    cfg_.dirty_column_en = true;
    cfg_.resetMapSize();
    init();
  }
  const double getSystemWalltimeNow() override { return now; }
  double now = 1.;
  void scan(int mx, const char * expectedRefresh)
  {
    const Pose pose(Vec3f((mx + 100.5) * resolution, .025, .26), super_utils::Quatf::Identity());
    PointCloud cloud;
    std::vector<Eigen::Vector3f> points;
    auto add = [&](float x, float y, float z) {
      PclPoint point;
      point.x = x;
      point.y = y;
      point.z = z;
      point.intensity = 1.f;
      cloud.push_back(point);
      points.emplace_back(x, y, z);
    };
    for (int x = 43; x <= 47; ++x)
      for (int y = 0; y <= 4; ++y)
        if (x != 45 || y != 2)
          add((x + .5f) * .05f, (y + .5f) * .05f, 0.f);
    for (float z : {.025f, .075f, .125f, .175f, .225f, .25f})
      add(2.25f, .125f, z);
    updateMap(cloud, pose);
    ASSERT_EQ(mapWidth(), 201);
    ASSERT_EQ(mapHeight(), 201);
    ASSERT_EQ(localMapMinIndex().x(), mx);
    ASSERT_EQ(runtime_stats_.projection_refresh_reason, expectedRefresh);
    ASSERT_EQ(runtime_stats_.hit_count, cloud.size());
    const int id = (2 - localMapMinIndex().y()) * mapWidth() + 45 - mx;
    ASSERT_EQ(layer_->cells()[id].raw_terrain, TerrainType::OBSTACLE);
    EXPECT_NEAR(layer_->cells()[id].last_hit_time, now, 1.e-5);
    ASSERT_EQ(dynamic_foreground_mask_[id], 1);
    ASSERT_EQ(dynamic_foreground_mask_[id - 1], 0);
    ASSERT_EQ(layer_->cells()[id - 1].terrain, TerrainType::FLAT_GROUND);
    ASSERT_NEAR(layer_->cells()[id - 1].ground_z, 0., .001);
    const auto obs = currentHits(points,
      layer_->cells(),
      dynamic_foreground_mask_,
      localMapMinIndex().head<2>().eval(),
      layer_->width(),
      getResolution(),
      cfg_.foreground_min_height_above_ground,
      cfg_.foreground_max_height_above_ground,
      pose.first.cast<float>());
    ASSERT_EQ(obs.hits.size(), 5u);
    EXPECT_EQ(obs.hits.front().z(), .075f);
    EXPECT_EQ(obs.hits.back(), Eigen::Vector3f(2.25f, .125f, .25f));
  }
};

TEST(CurrentHits, LiveRaycastAndForegroundAgreeOnFullAndDirtyScans)
{
  LiveColumnMap map;
  ASSERT_NO_FATAL_FAILURE(map.scan(-22, "full_geometry_changed"));
  map.now = 1.1;
  ASSERT_NO_FATAL_FAILURE(map.scan(-21, "dirty_update"));
}

// Exercise the live raycast, projection and published snapshot. Only the timing
// of the map transform is controlled. The second surface is one cell beyond
// the configured two-cell prior dilation.
class PriorForeground
: public LiveColumnMap
, public ::testing::Test
{
protected:
  bool available = false;
  PriorMapTransform2D transform;
  const Pose sensor{Vec3f(.025, .025, .26), super_utils::Quatf::Identity()};

  void SetUp() override
  {
    cfg_.prior_map_enable = true;
    prior_map_.loaded = true;
    prior_map_.resolution = resolution;
    prior_map_.width = 60;
    prior_map_.height = 12;
    prior_map_.occupied.assign(60 * 12, 0);
    prior_map_.occupied[(12 - 1 - 2) * 60 + 45] = 1;
  }

  bool getPriorMapTransform(PriorMapTransform2D & out) override
  {
    out = transform;
    return available;
  }

  ForegroundObservation observe(int otherY = 5)
  {
    now += .05;
    PointCloud cloud;
    std::vector<Eigen::Vector3f> points;
    for (int y : {2, otherY}) {
      for (float z : {.025f, .075f, .125f, .175f, .225f, .275f}) {
        PclPoint point;
        point.x = 2.275f;
        point.y = (y + .5f) * .05f;
        point.z = z;
        point.intensity = 1.f;
        cloud.push_back(point);
        points.emplace_back(point.x, point.y, point.z);
      }
    }
    const auto previous = query_->snapshot();
    updateMap(cloud, sensor);
    const auto field = query_->snapshot();
    if (!field || field == previous || field->field_stale)
      return {};
    EXPECT_EQ(field->dynamic_foreground, dynamicForegroundMask());
    return currentHits(points,
      layer_->cells(),
      dynamicForegroundMask(),
      localMapMinIndex().head<2>().eval(),
      layer_->width(),
      getResolution(),
      cfg_.foreground_min_height_above_ground,
      cfg_.foreground_max_height_above_ground,
      sensor.first.cast<float>());
  }

  void expectOnly(const ForegroundObservation & obs, int y)
  {
    ASSERT_TRUE(obs.valid);
    ASSERT_FALSE(obs.hits.empty());
    for (const auto & hit : obs.hits)
      EXPECT_FLOAT_EQ(hit.y(), (y + .5f) * .05f);
  }
};

TEST_F(PriorForeground, CloudBeforeTransformCannotSeedAWallTrack)
{
  const auto early = observe();
  EXPECT_FALSE(early.valid) << "premature hits: " << early.hits.size();
  EXPECT_TRUE(early.hits.empty());
  EXPECT_TRUE(dynamicForegroundMask().empty());
  EXPECT_FALSE(query_->snapshot());
  EXPECT_FALSE(observe().valid);
  available = true;
  expectOnly(observe(), 5);
}

TEST_F(PriorForeground, PriorOnlyReturnsStillBoundVisibility)
{
  available = true;
  const auto obs = observe(2);
  ASSERT_TRUE(obs.valid);
  EXPECT_TRUE(obs.hits.empty());
  EXPECT_GT(obs.nearReturn[0], 0.f);
  EXPECT_FALSE(obs.seesThrough({2.275, .125}, .36));
  ASSERT_TRUE(query_->snapshot());
  const auto field = query_->snapshot();
  const int wall = (2 - localMapMinIndex().y()) * field->width + 45 - localMapMinIndex().x();
  EXPECT_NE(field->obstacle_sources.at(wall) & obstacle_source::kPrior, 0);
  EXPECT_EQ(field->values.at(wall), 254U);
}

TEST_F(PriorForeground, ReadyFirstScanPreservesMovingNeighbor)
{
  available = true;
  expectOnly(observe(), 5);
  expectOnly(observe(6), 6);
}

TEST_F(PriorForeground, FailedLookupCannotReuseAnOldProjection)
{
  available = true;
  expectOnly(observe(), 5);
  available = false;
  EXPECT_FALSE(observe().valid);
  EXPECT_FALSE(query_->snapshot());
  available = true;
  expectOnly(observe(), 5);
  transform.ty = -3 * resolution;
  expectOnly(observe(), 2);
  transform.ty = 0;
  expectOnly(observe(), 5);
}

TEST_F(PriorForeground, EpochRequiresAnotherProjectionEvenAtTheSameOrigin)
{
  available = true;
  expectOnly(observe(), 5);
  const auto prior = query_->snapshot();
  ASSERT_TRUE(prior);
  resetForFrontendEpoch();
  available = false;
  EXPECT_FALSE(observe().valid);
  available = true;
  expectOnly(observe(), 5);
  ASSERT_TRUE(query_->snapshot());
  EXPECT_GT(query_->snapshot()->snapshot_sequence, prior->snapshot_sequence);
}

TEST_F(PriorForeground, RequiredPriorCannotFallBackToLiveOnly)
{
  available = true;
  prior_map_.loaded = false;
  EXPECT_FALSE(observe().valid);
  EXPECT_FALSE(query_->snapshot());
  prior_map_.loaded = true;
  expectOnly(observe(), 5);
}

TEST_F(PriorForeground, DisabledPriorNeedsNoTransform)
{
  cfg_.prior_map_enable = false;
  const auto obs = observe();
  ASSERT_TRUE(obs.valid);
  ASSERT_FALSE(obs.hits.empty());
  EXPECT_NE(obs.hits.front().y(), obs.hits.back().y());
}
}  // namespace
}  // namespace rog_map

namespace rog_map {
TEST_F(CurrentHitColumns, ElevatedNeighbourCannotEraseMeasuredVerticalFace)
{
  const int column = index(45, 2);
  mask[column] = 1;
  cells[column].occupied_z_min_abs = .02f;
  cells[column].occupied_z_max_abs = .26f;
  auto & top = cells[index(44, 2)];
  top.terrain = TerrainType::FLAT_GROUND;
  top.ground_z = .32f;
  const Eigen::Vector3f face{2.25f, .125f, .25f};
  EXPECT_EQ(read(face).hits.size(), 1u);
  auto & ground = cells[index(46, 2)];
  ground.terrain = TerrainType::SLOPE;
  ground.ground_z = .01f;
  EXPECT_EQ(read(face).hits.size(), 1u);
  EXPECT_TRUE(read({face.x(), face.y(), .04f}).hits.empty());
  mask[column] = 0;
  EXPECT_TRUE(read(face).hits.empty());
}
}  // namespace rog_map

namespace rog_map {
class PencilRays : public LiveColumnMap
{
public:
  bool remainsOccupied(int cap, bool hitAgain, bool occluded)
  {
    const Pose sensor(Vec3f(.025, .025, .275), super_utils::Quatf::Identity());
    cfg_.raycast_max_miss_per_frame = cap;
    cfg_.decay_en = false;
    cfg_.raycast_deduplicate_endpoints = true;
    const Vec3f target(1.025, .025, .275);
    PointCloud cloud;
    cloud.emplace_back(1.025f, .025f, .275f, 1.f);
    updateMap(cloud, sensor);
    EXPECT_TRUE(isOccupied(target));
    cloud.clear();
    // Separate far returns pass through the same nearer voxel. A visit
    // to a saturated free cell in between cannot consume the other rays.
    for (int i = 0; i < 4; ++i)
      cloud.emplace_back((occluded ? .425f : 2.025f) + .1f * i, .018f + .004f * i, .275f, 1.f);
    if (hitAgain)
      cloud.emplace_back(1.025f, .025f, .275f, 1.f);
    now += .05;
    updateMap(cloud, sensor);
    return isOccupied(target);
  }
};

TEST(CurrentHits, OverlappingRaysKeepIndependentMissEvidenceUpToTheCap)
{
  EXPECT_FALSE(PencilRays().remainsOccupied(4, false, false));
  EXPECT_TRUE(PencilRays().remainsOccupied(2, false, false));
  EXPECT_TRUE(PencilRays().remainsOccupied(4, true, false));
  EXPECT_TRUE(PencilRays().remainsOccupied(4, false, true));
}
}  // namespace rog_map
