#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include <rog_map/rog_map.h>

namespace rog_map {
namespace {

class TestableROGMap : public ROGMap
{
public:
  explicit TestableROGMap(const Config & cfg)
  {
    cfg_ = cfg;
    init();
  }

  void setNow(double t) { now_ = t; }
  const double getSystemWalltimeNow() override { return now_; }

  const ProjectionLayer & projectionLayer() const { return *layer_; }
  const RuntimeStats & lastStats() const { return runtime_stats_; }
  auto snapshot() const { return query_->snapshot(); }
  auto project(const ProjectionLayer & layer)
  {
    *layer_ = layer;
    fused_projection_mask_ = layer.mask();
    fused_projection_values_ = layer.values();
    refreshQuery();
    return snapshot();
  }

  void setPriorWall()
  {
    prior_map_.loaded = true;
    prior_map_.resolution = cfg_.resolution;
    prior_map_.origin_x = -0.05;
    prior_map_.origin_y = -1.05;
    prior_map_.width = 3;
    prior_map_.height = 1;
    prior_map_.occupied = {1, 1, 1};
  }

  bool getPriorMapTransform(PriorMapTransform2D & transform) override
  {
    transform = {};
    return prior_map_.loaded;
  }

  uint8_t fusedMaskAtWorld(const Eigen::Vector3d & pos) const
  {
    unsigned int x, y;
    if (!query_->worldToMap(pos.x(), pos.y(), x, y)) {
      return 255U;
    }
    return fused_projection_mask_.at(static_cast<size_t>(y) * layer_->width() + x);
  }

  bool queryCellAtWorld(double wx, double wy, CellData & out) const
  {
    const auto & l = *layer_;
    if (l.empty()) {
      return false;
    }
    const int ix = static_cast<int>(std::floor((wx - l.origin().x()) / l.resolution()));
    const int iy = static_cast<int>(std::floor((wy - l.origin().y()) / l.resolution()));
    if (ix < 0 || iy < 0 || ix >= l.width() || iy >= l.height()) {
      return false;
    }
    out = l.cells()[static_cast<size_t>(iy) * static_cast<size_t>(l.width()) + static_cast<size_t>(ix)];
    return true;
  }

  uint8_t foregroundAtWorld(double wx, double wy) const
  {
    const auto & l = *layer_;
    if (l.empty() || dynamic_foreground_mask_.empty()) {
      return 0U;
    }
    const int ix = static_cast<int>(std::floor((wx - l.origin().x()) / l.resolution()));
    const int iy = static_cast<int>(std::floor((wy - l.origin().y()) / l.resolution()));
    if (ix < 0 || iy < 0 || ix >= l.width() || iy >= l.height()) {
      return 0U;
    }
    return dynamic_foreground_mask_[static_cast<size_t>(iy) * static_cast<size_t>(l.width()) +
                                    static_cast<size_t>(ix)];
  }

private:
  double now_{1.0};
};

Config makeBaseConfig(bool parallel_raycast = false, bool dirty_column = true)
{
  Config cfg;
  cfg.resolution = 0.05;
  cfg.inflation_resolution = 0.05;
  cfg.inflation_enable = false;
  cfg.inflation_step = 1;
  cfg.unk_inflation_en = false;
  cfg.unk_inflation_step = 0;
  cfg.intensity_thresh = -1;
  cfg.point_filt_num = 1;
  cfg.map_size_d = Vec3f(8.0, 8.0, 1.5);
  cfg.map_sliding_en = true;
  cfg.map_sliding_thresh = 0.2;
  cfg.map_center_offset_enable = false;
  cfg.fix_map_origin = Vec3f::Zero();
  cfg.ros_callback_en = false;
  cfg.visualization_en = false;
  cfg.frontier_extraction_en = false;
  cfg.esdf_en = false;

  cfg.raycasting_en = true;
  cfg.batch_update_size = 1;
  cfg.raycast_range_min = 0.05;
  cfg.raycast_range_max = 10.0;
  cfg.sqr_raycast_range_min = cfg.raycast_range_min * cfg.raycast_range_min;
  cfg.sqr_raycast_range_max = cfg.raycast_range_max * cfg.raycast_range_max;
  cfg.local_update_box_d = Vec3f(8.0, 8.0, 2.0);
  cfg.p_hit = 0.90f;
  cfg.p_miss = 0.45f;
  cfg.p_min = 0.12f;
  cfg.p_max = 0.97f;
  cfg.p_occ = 0.85f;
  cfg.p_free = 0.499f;
  auto logit = [](float p) {
    return std::log(p / (1.0f - p));
  };
  cfg.l_hit = logit(cfg.p_hit);
  cfg.l_miss = logit(cfg.p_miss);
  cfg.l_min = logit(cfg.p_min);
  cfg.l_max = logit(cfg.p_max);
  cfg.l_occ = logit(cfg.p_occ);
  cfg.l_free = logit(cfg.p_free);
  cfg.parallel_raycast_en = parallel_raycast;
  cfg.raycast_num_threads = 4;
  cfg.raycast_deduplicate_endpoints = true;
  cfg.raycast_max_miss_per_frame = 32;

  cfg.virtual_ground_height = -1.20;
  cfg.virtual_ceil_height = 1.80;

  cfg.decay_en = true;
  cfg.keep_time = 0.5;
  cfg.decay_clear_time = 1.0;
  cfg.decay_active_list_en = true;

  cfg.layer_en = true;
  cfg.unknown_as_occupied = false;
  cfg.min_observed_voxels = 2;
  cfg.passable_cost = 50;
  cfg.passable_as_free = true;
  cfg.layer_hysteresis_en = false;
  cfg.layer_hysteresis_count = 1;
  cfg.layer_obstacle_hold_time = 0.0;
  cfg.layer_mask_filter_en = true;
  cfg.layer_fill_occ_min = 8;
  cfg.layer_denoise_occ_max = 0;

  cfg.terrain_seg_enable = true;
  cfg.terrain_robot_relative_z = true;
  cfg.terrain_scan_z_rel_min = -0.70;
  cfg.terrain_scan_z_rel_max = 0.80;
  cfg.terrain_surface_thickness_max = 0.10;
  cfg.terrain_flat_slope_max_deg = 8.0;
  cfg.terrain_slope_max_deg = 28.0;
  cfg.terrain_slope_residual_max = 0.035;
  cfg.terrain_cliff_height_min = 0.045;
  cfg.terrain_cliff_shadow_check = true;
  cfg.terrain_cliff_free_air_margin = 0.05;
  cfg.terrain_plane_fit_radius = 2;
  cfg.terrain_plane_fit_min_neighbors = 4;
  cfg.terrain_tunnel_clearance_min = 0.20;
  cfg.terrain_tunnel_clearance_max = 0.65;
  cfg.terrain_tunnel_min_free_voxels = 1;

  cfg.foreground_enable = true;
  cfg.foreground_prior_dilate_cells = 2;
  cfg.foreground_max_age = 0.5;
  cfg.foreground_min_height_above_ground = 0.06;
  cfg.foreground_max_height_above_ground = 1.20;

  cfg.field_en = true;
  cfg.field_inflation_radius = 0.0;
  cfg.field_max_distance = 5.0;
  cfg.field_min_distance = -2.0;
  cfg.field_clamp_distance_en = true;
  cfg.field_interpolation = "quadratic";

  cfg.dirty_column_en = dirty_column;
  cfg.dirty_full_ratio = 0.30;
  cfg.performance_enable = true;

  cfg.resetMapSize();
  return cfg;
}

void addPoint(PointCloud & cloud, double x, double y, double z)
{
  PclPoint pt;
  pt.x = static_cast<float>(x);
  pt.y = static_cast<float>(y);
  pt.z = static_cast<float>(z);
  pt.intensity = 100.0f;
  cloud.push_back(pt);
}

void addFlatPatch(
  PointCloud & cloud, double x0, double x1, double y0, double y1, double z, double step = 0.025)
{
  for (double x = x0; x <= x1 + 1e-6; x += step) {
    for (double y = y0; y <= y1 + 1e-6; y += step) {
      addPoint(cloud, x, y, z);
    }
  }
}

void addWall(PointCloud & cloud,
  double x0,
  double x1,
  double y0,
  double y1,
  double z0,
  double z1,
  double xy_step = 0.025,
  double z_step = 0.025)
{
  for (double x = x0; x <= x1 + 1e-6; x += xy_step) {
    for (double y = y0; y <= y1 + 1e-6; y += xy_step) {
      for (double z = z0; z <= z1 + 1e-6; z += z_step) {
        addPoint(cloud, x, y, z);
      }
    }
  }
}

TEST(RogMapAlignment, SlidingThresholdUsesPublishedCellCenter)
{
  const auto cfg = makeBaseConfig();
  TestableROGMap map(cfg);
  PointCloud cloud;
  addPoint(cloud, 1.0, 0.0, 0.0);
  Pose pose(Vec3f(0.025, 0.025, 0.025), super_utils::Quatf::Identity());
  map.updateMap(cloud, pose);
  // A 21 cm move towards negative X is only 18.5 cm from the lower corner.
  pose.first.x() -= 0.21;
  map.updateMap(cloud, pose);
  const auto & layer = map.projectionLayer();
  const double center_x = layer.origin().x() + 0.5 * layer.width() * layer.resolution();
  EXPECT_NEAR(center_x, map.getLocalMapOrigin().x(), 1e-9);
  EXPECT_LE(std::abs(center_x - pose.first.x()), cfg.map_sliding_thresh);
}

TEST(RogMapAlignment, SmallYawCorrectionMovesDistantPriorCell)
{
  PriorMapData prior;
  prior.loaded = true;
  prior.resolution = 0.05;
  prior.origin_x = 10.0;
  prior.width = 1;
  prior.height = 2;
  prior.occupied = {1, 0};
  auto refresh = [&] {
    return refreshPriorMapProjectionCache(prior, 200, 0, 1, 1, 0.05, 10.0, 0.0);
  };
  ASSERT_TRUE(updatePriorMapTransform(prior, {}));
  ASSERT_TRUE(refresh());
  ASSERT_EQ(prior.cached_mask.at(0), 1U);
  // At 10 m, 0.005 rad moves the projected sample by one 5 cm row.
  const PriorMapTransform2D correction{0.0, 0.0, 0.005};
  updatePriorMapTransform(prior, correction);
  EXPECT_TRUE(refresh());
  EXPECT_EQ(prior.cached_mask.at(0), 0U);
  EXPECT_FALSE(updatePriorMapTransform(prior, correction));
  EXPECT_FALSE(refresh());
}

TEST(RogMapV2TerrainTest, FlatGroundAtMultipleElevations)
{
  auto cfg = makeBaseConfig();
  TestableROGMap map(cfg);

  // Robot at z=0.0, floor at z=-0.32 (matches RMUC spawn lidar height)
  PointCloud cloud;
  addFlatPatch(cloud, -2.5, 2.5, -2.5, 2.5, -0.32);
  // Add far wall rays above floor so rays carve free space above the ground
  addWall(cloud, 2.8, 2.8, -2.0, 2.0, -0.25, 0.40, 0.05, 0.05);

  Pose pose(Vec3f(0.0, 0.0, 0.0), super_utils::Quatf::Identity());
  for (int i = 0; i < 3; ++i) {
    map.setNow(1.0 + i * 0.1);
    map.updateMap(cloud, pose);
  }

  CellData c;
  ASSERT_TRUE(map.queryCellAtWorld(1.0, 0.0, c));
  EXPECT_EQ(c.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(c.mask, 1U);
  EXPECT_LT(c.slope_deg, 3.0f);

  // Move robot onto an elevated highland (z_robot=+0.34, ground=+0.02) at a new XY location
  // (after old lower floor is outside or decayed)
  PointCloud high_cloud;
  addFlatPatch(high_cloud, 3.0, 8.0, -2.5, 2.5, 0.02);
  addWall(high_cloud, 8.3, 8.3, -2.0, 2.0, 0.10, 0.70, 0.05, 0.05);
  Pose high_pose(Vec3f(5.5, 0.0, 0.34), super_utils::Quatf::Identity());
  for (int i = 0; i < 3; ++i) {
    map.setNow(3.0 + i * 0.1);
    map.updateMap(high_cloud, high_pose);
  }
  ASSERT_TRUE(map.queryCellAtWorld(6.5, 0.0, c));
  EXPECT_EQ(c.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(c.mask, 1U);
}

TEST(RogMapV2TerrainTest, NarrowCorridorPreservesFullEsdfClearance)
{
  auto cfg = makeBaseConfig();
  TestableROGMap map(cfg);

  // Simulate RMUC 2026 0.75 m narrow tunnel approach corridor (walls at y = -0.375 and +0.375)
  // including wall-foot bevel hits right along the wall face.
  PointCloud cloud;
  addFlatPatch(cloud, -1.5, 2.5, -0.34, 0.34, -0.32, 0.025);
  addWall(cloud, -1.5, 2.5, -0.42, -0.37, -0.32, 0.35, 0.025, 0.025);
  addWall(cloud, -1.5, 2.5, 0.37, 0.42, -0.32, 0.35, 0.025, 0.025);

  Pose pose(Vec3f(0.0, 0.0, 0.0), super_utils::Quatf::Identity());
  for (int i = 0; i < 3; ++i) {
    map.setNow(1.0 + i * 0.1);
    map.updateMap(cloud, pose);
  }

  CellData center_c, near_wall_c;
  ASSERT_TRUE(map.queryCellAtWorld(1.0, 0.0, center_c));
  EXPECT_EQ(center_c.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(center_c.mask, 1U);

  ASSERT_TRUE(map.queryCellAtWorld(1.0, 0.25, near_wall_c));
  EXPECT_EQ(near_wall_c.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(near_wall_c.mask, 1U);

  auto qi = map.getQueryInterface();
  ASSERT_NE(qi, nullptr);
  double dist = 0.0;
  Eigen::Vector3d grad;
  ASSERT_TRUE(qi->evaluate(Eigen::Vector3d(1.0, 0.0, 0.0), dist, grad));
  EXPECT_GT(dist, 0.28);  // Full corridor width preserved (> 0.25 m robot_radius)
}

TEST(RogMapV2TerrainTest, TraversableRampVsSteepWall)
{
  auto cfg = makeBaseConfig();
  TestableROGMap map(cfg);

  PointCloud cloud;
  // Flat approach x in [-2.0, 0.5], 16-deg ramp x in [0.5, 2.0], elevated plateau x in [2.0, 3.0]
  const double slope_16 = std::tan(16.0 * M_PI / 180.0);
  const double plateau_z = -0.32 + 1.5 * slope_16;
  for (double x = -2.0; x <= 3.0; x += 0.025) {
    double z = -0.32;
    if (x > 0.5 && x < 2.0) {
      z = -0.32 + (x - 0.5) * slope_16;
    } else if (x >= 2.0) {
      z = plateau_z;
    }
    for (double y = -1.5; y <= 1.5; y += 0.025) {
      addPoint(cloud, x, y, z);
    }
  }
  // Steep 42-deg non-traversable bank at y in [-2.8, -2.0], x in [0.5, 1.5]
  const double slope_42 = std::tan(42.0 * M_PI / 180.0);
  for (double x = 0.5; x <= 1.5; x += 0.025) {
    const double z = -0.32 + (x - 0.5) * slope_42;
    for (double y = -2.8; y <= -2.0; y += 0.025) {
      addPoint(cloud, x, y, z);
    }
  }

  Pose pose(Vec3f(0.0, 0.0, 0.20), super_utils::Quatf::Identity());
  for (int i = 0; i < 4; ++i) {
    map.setNow(1.0 + i * 0.1);
    map.updateMap(cloud, pose);
  }

  CellData flat_c, ramp_c, plateau_c, steep_c;
  ASSERT_TRUE(map.queryCellAtWorld(0.1, 0.0, flat_c));
  EXPECT_EQ(flat_c.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(flat_c.mask, 1U);

  ASSERT_TRUE(map.queryCellAtWorld(1.25, 0.0, ramp_c));
  EXPECT_EQ(ramp_c.terrain, TerrainType::SLOPE);
  EXPECT_EQ(ramp_c.mask, 1U);
  EXPECT_NEAR(ramp_c.slope_deg, 16.0f, 3.0f);

  ASSERT_TRUE(map.queryCellAtWorld(2.4, 0.0, plateau_c));
  EXPECT_EQ(plateau_c.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(plateau_c.mask, 1U);

  ASSERT_TRUE(map.queryCellAtWorld(1.0, -2.4, steep_c));
  EXPECT_EQ(steep_c.mask, 0U);
  EXPECT_TRUE(steep_c.terrain == TerrainType::OBSTACLE || steep_c.terrain == TerrainType::CLIFF_EDGE);
}

TEST(RogMapV2TerrainTest, FlatTunnelSlopedTunnelAndLowBeam)
{
  auto cfg = makeBaseConfig();
  TestableROGMap map(cfg);

  PointCloud cloud;
  // Surrounding flat floor ONLY outside the sloped tunnel footprint (solid ramps have no visible floor
  // underneath)
  addFlatPatch(cloud, -2.5, 3.0, -2.5, 1.05, -0.32);
  addFlatPatch(cloud, -2.5, 0.48, 1.05, 2.5, -0.32);
  addFlatPatch(cloud, 2.22, 3.0, 1.05, 2.5, -0.32);

  // 1) Flat tunnel at x in [0.8, 1.8], y in [-0.5, 0.5]: floor -0.32, roof -0.05..+0.05 (0.27m clearance)
  addWall(cloud, 0.8, 1.8, -0.5, 0.5, -0.05, 0.05, 0.025, 0.025);
  // Tunnel side walls at y = -0.6 and y = +0.6
  addWall(cloud, 0.8, 1.8, -0.62, -0.58, -0.32, 0.05, 0.025, 0.025);
  addWall(cloud, 0.8, 1.8, 0.58, 0.62, -0.32, 0.05, 0.025, 0.025);
  // Far back wall behind tunnel so rays shoot through the tunnel hollow gap!
  addWall(cloud, 2.8, 2.8, -1.5, 1.0, -0.30, 0.30, 0.05, 0.04);

  // 2) Sloped tunnel (RMUC lower_left style!) at x in [0.8, 1.5], y in [1.2, 2.0]:
  //    14-deg floor climbing from -0.32 at x=0.5 to -0.07 at x=1.5, roof at +0.20..+0.30 (0.27-0.33m
  //    clearance)
  const double slope_14 = std::tan(14.0 * M_PI / 180.0);
  for (double x = 0.5; x <= 2.2; x += 0.025) {
    const double z_floor = -0.32 + std::clamp(x - 0.5, 0.0, 1.0) * slope_14;
    for (double y = 1.1; y <= 2.1; y += 0.025) {
      addPoint(cloud, x, y, z_floor);
    }
  }
  addWall(cloud, 0.8, 1.5, 1.2, 2.0, 0.20, 0.30, 0.025, 0.025);
  addWall(cloud, 2.6, 2.6, 1.1, 2.1, -0.05, 0.35, 0.05, 0.04);

  // 3) Low impassable beam at x in [-1.8, -1.0], y in [-0.5, 0.5]: roof at -0.20..-0.10 (only 0.12m
  // clearance!)
  addWall(cloud, -1.8, -1.0, -0.5, 0.5, -0.20, -0.10, 0.025, 0.025);
  addWall(cloud, -2.5, -2.5, -1.0, 1.0, -0.30, 0.20, 0.05, 0.04);

  // Sensor height sits mid-tunnel so rays pass straight through both flat and sloped hollow gaps
  Pose pose(Vec3f(0.0, 0.0, -0.05), super_utils::Quatf::Identity());
  for (int i = 0; i < 4; ++i) {
    map.setNow(1.0 + i * 0.1);
    map.updateMap(cloud, pose);
  }

  CellData flat_tun, tun_wall, sloped_tun, low_beam;
  ASSERT_TRUE(map.queryCellAtWorld(1.3, 0.0, flat_tun));
  EXPECT_EQ(flat_tun.terrain, TerrainType::TUNNEL);
  EXPECT_EQ(flat_tun.mask, 1U);
  EXPECT_GT(flat_tun.tunnel_clearance, 0.22f);

  ASSERT_TRUE(map.queryCellAtWorld(1.3, 0.60, tun_wall));
  EXPECT_EQ(tun_wall.terrain, TerrainType::OBSTACLE);
  EXPECT_EQ(tun_wall.mask, 0U);

  ASSERT_TRUE(map.queryCellAtWorld(1.15, 1.6, sloped_tun));
  EXPECT_EQ(sloped_tun.terrain, TerrainType::TUNNEL);
  EXPECT_EQ(sloped_tun.mask, 1U);
  unsigned int x, y;
  ASSERT_TRUE(map.getQueryInterface()->worldToMap(1.15, 1.6, x, y));
  const auto snapshot = map.snapshot();
  const auto idx = y * snapshot->width + x;
  EXPECT_EQ(static_cast<TerrainType>(snapshot->terrain_types[idx]), TerrainType::TUNNEL);
  EXPECT_FLOAT_EQ(snapshot->ground_z[idx], sloped_tun.ground_z);
  EXPECT_NEAR(snapshot->slope_deg[idx], 14., 2.);

  ASSERT_TRUE(map.queryCellAtWorld(-1.4, 0.0, low_beam));
  EXPECT_EQ(low_beam.terrain, TerrainType::OBSTACLE);
  EXPECT_EQ(low_beam.mask, 0U);
}

TEST(RogMapV2TerrainTest, FiveCmHighlandCliffAndRmucRimCurb)
{
  auto cfg = makeBaseConfig();
  TestableROGMap map(cfg);

  PointCloud cloud;
  // Lower floor x in [-2.0, 1.0) at z = -0.320 (excluding the solid RMUC highland footprint)
  addFlatPatch(cloud, -2.0, 0.99, -2.0, 0.95, -0.320, 0.02);
  addFlatPatch(cloud, -0.90, 0.99, 0.95, 2.2, -0.320, 0.02);
  // 5.0 cm elevated highland x in [1.0, 2.5] at z = -0.270 (exact 5 cm cliff along x = 1.0!)
  addFlatPatch(cloud, 1.01, 2.5, -2.0, 2.0, -0.270, 0.02);

  // Also test RMUC 2026 highland rim curb: highland at z = -0.020, curb lip at z = +0.027 (+4.7 cm)
  // placed at x in [-2.0, -0.95], y in [1.0, 2.2] (solid highland, no floor visible underneath!)
  addFlatPatch(cloud, -2.0, -1.11, 1.0, 2.2, -0.020, 0.02);
  addFlatPatch(cloud, -1.09, -0.95, 1.0, 2.2, 0.027, 0.02);

  Pose pose(Vec3f(0.0, 0.0, 0.10), super_utils::Quatf::Identity());
  for (int i = 0; i < 4; ++i) {
    map.setNow(1.0 + i * 0.1);
    map.updateMap(cloud, pose);
  }

  CellData lower_flat, edge_lo, edge_hi, upper_flat, curb_cell;
  ASSERT_TRUE(map.queryCellAtWorld(0.5, 0.0, lower_flat));
  EXPECT_EQ(lower_flat.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(lower_flat.mask, 1U);

  ASSERT_TRUE(map.queryCellAtWorld(0.975, 0.0, edge_lo));
  ASSERT_TRUE(map.queryCellAtWorld(1.025, 0.0, edge_hi));
  // Crisp 1-cell cliff rim: elevated edge cell is CLIFF_EDGE (occupied) while lower flat floor stays FREE
  EXPECT_EQ(edge_lo.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(edge_lo.mask, 1U);
  EXPECT_EQ(edge_hi.terrain, TerrainType::CLIFF_EDGE);
  EXPECT_EQ(edge_hi.mask, 0U);

  ASSERT_TRUE(map.queryCellAtWorld(1.6, 0.0, upper_flat));
  EXPECT_EQ(upper_flat.terrain, TerrainType::FLAT_GROUND);
  EXPECT_EQ(upper_flat.mask, 1U);

  // Check 4.7 cm RMUC highland curb lip detection
  ASSERT_TRUE(map.queryCellAtWorld(-1.075, 1.6, curb_cell));
  EXPECT_EQ(curb_cell.terrain, TerrainType::CLIFF_EDGE);
  EXPECT_EQ(curb_cell.mask, 0U);
}

TEST(RogMapV2TerrainTest, DynamicForegroundSeparationAndEsdfAndDecay)
{
  auto cfg = makeBaseConfig();
  TestableROGMap map(cfg);

  // Frame 1: flat floor + 5 cm cliff at x=2.0 + dynamic box obstacle at (1.0, 0.0) height 0.35m
  PointCloud cloud;
  addFlatPatch(cloud, -2.5, 1.99, -2.5, 2.5, -0.32);
  addFlatPatch(cloud, 2.01, 2.8, -2.5, 2.5, -0.27);
  addWall(cloud, 0.90, 1.15, -0.15, 0.15, -0.30, 0.05, 0.025, 0.025);

  Pose pose(Vec3f(0.0, 0.0, 0.0), super_utils::Quatf::Identity());
  for (int i = 0; i < 3; ++i) {
    map.setNow(1.0 + i * 0.1);
    map.updateMap(cloud, pose);
  }

  // Dynamic obstacle cell must be marked dynamic foreground; flat floor and 5cm cliff must NOT.
  EXPECT_EQ(map.foregroundAtWorld(1.02, 0.0), 1U);
  EXPECT_EQ(map.foregroundAtWorld(0.30, 0.0), 0U);
  EXPECT_EQ(map.foregroundAtWorld(2.025, 0.0), 0U);

  vec_E<Vec3f> fg_pts;
  map.extractDynamicForegroundCloud(fg_pts);
  EXPECT_GT(fg_pts.size(), 5U);
  for (const auto & p : fg_pts) {
    EXPECT_GT(p.z(), -0.32 + 0.04);  // Ground stripped out
    EXPECT_NEAR(p.x(), 1.025, 0.25);
    EXPECT_NEAR(p.y(), 0.0, 0.25);
  }

  // Check planning 2D ESDF query interface
  auto qi = map.getQueryInterface();
  ASSERT_NE(qi, nullptr);
  double dist_free = 0.0, dist_obs = 0.0;
  Eigen::Vector3d grad_free, grad_obs;
  ASSERT_TRUE(qi->evaluate(Eigen::Vector3d(0.3, 0.0, 0.0), dist_free, grad_free));
  ASSERT_TRUE(qi->evaluate(Eigen::Vector3d(1.02, 0.0, 0.0), dist_obs, grad_obs));
  EXPECT_GT(dist_free, 0.4);
  EXPECT_LE(dist_obs, 0.0);

  // Remove the box obstacle and advance past decay_clear_time (1.0s) -> obstacle must clear!
  PointCloud clear_cloud;
  addFlatPatch(clear_cloud, -2.5, 1.99, -2.5, 2.5, -0.32);
  addFlatPatch(clear_cloud, 2.01, 2.8, -2.5, 2.5, -0.27);
  for (int i = 0; i < 6; ++i) {
    map.setNow(2.6 + i * 0.1);
    map.updateMap(clear_cloud, pose);
  }
  CellData cleared_c;
  ASSERT_TRUE(map.queryCellAtWorld(1.02, 0.0, cleared_c));
  EXPECT_EQ(cleared_c.mask, 1U);
  EXPECT_EQ(map.foregroundAtWorld(1.02, 0.0), 0U);
}

TEST(RogMapV2TerrainTest, GroundReturnsCannotKeepForegroundTrailInFusedEsdf)
{
  auto cfg = makeBaseConfig();
  cfg.prior_map_enable = true;
  cfg.raycasting_en = false;
  cfg.layer_obstacle_hold_time = 1.5;
  cfg.terrain_cliff_shadow_check = false;
  cfg.foreground_prior_dilate_cells = 6;
  cfg.foreground_min_height_above_ground = .15;
  TestableROGMap map(cfg);
  map.setPriorWall();

  PointCloud steady;
  addFlatPatch(steady, -0.3, 1.99, -1.2, 1.0, -0.32);
  addFlatPatch(steady, 2.01, 2.35, -0.3, 0.3, -0.27);
  addWall(steady, 0.925, 1.125, 0.525, 0.725, -0.275, 0.075, 0.05, 0.05);
  PointCloud moving = steady;
  addWall(moving, 0.925, 1.125, -0.125, 0.125, -0.275, 0.075, 0.05, 0.05);

  const Pose pose(Vec3f(0.025, 0.025, 0.10), super_utils::Quatf::Identity());
  const Eigen::Vector3d trail(1.025, 0.025, 0.), parked(1.025, .625, 0.);
  const Eigen::Vector3d prior(0.025, -1.025, 0.), cliff(2.025, 0.025, 0.);
  const auto query = map.getQueryInterface();
  const auto scan = [&](double stamp, const PointCloud & cloud) {
    map.setNow(stamp);
    map.updateMap(cloud, pose);
  };
  const auto expect_fused = [&](const Eigen::Vector3d & point, bool free) {
    const auto result = query->query(point);
    ASSERT_TRUE(result.ok);
    EXPECT_EQ(map.fusedMaskAtWorld(point), free ? 1U : 0U);
    EXPECT_EQ(result.distance > 0.0, free);
  };

  scan(1.00, moving);
  scan(1.10, steady);
  scan(1.20, steady);
  expect_fused(trail, false);
  const auto before = query->query(trail);
  scan(1.26, steady);
  const auto after = query->query(trail);
  EXPECT_EQ(after.projection_sequence, before.projection_sequence);
  EXPECT_GT(after.mask_sequence, before.mask_sequence);
  EXPECT_GT(after.field_sequence, before.field_sequence);
  expect_fused(trail, true);
  expect_fused(parked, false);
  expect_fused(prior, false);
  expect_fused(cliff, false);

  CellData cell;
  ASSERT_TRUE(map.queryCellAtWorld(cliff.x(), cliff.y(), cell));
  EXPECT_EQ(cell.terrain, TerrainType::CLIFF_EDGE);
  ASSERT_TRUE(map.queryCellAtWorld(trail.x(), trail.y(), cell));
  EXPECT_EQ(cell.raw_type, CellType::OCCUPIED);
  EXPECT_NEAR(cell.last_hit_time, 1.26, 1e-5);
  EXPECT_DOUBLE_EQ(cell.foreground_last_hit_time, 1.00);
  unsigned int x, y;
  ASSERT_TRUE(query->worldToMap(trail.x(), trail.y(), x, y));
  const auto snapshot = map.snapshot();
  const auto idx = y * snapshot->width + x;
  EXPECT_EQ(static_cast<CellType>(snapshot->types[idx]), CellType::FREE);
  EXPECT_EQ(static_cast<TerrainType>(snapshot->terrain_types[idx]), TerrainType::UNKNOWN);
  EXPECT_TRUE(snapshot->has_cliff_edge);

  scan(1.30, moving);
  expect_fused(trail, false);
  scan(2.40, steady);
  ASSERT_TRUE(map.queryCellAtWorld(trail.x(), trail.y(), cell));
  EXPECT_NE(cell.raw_type, CellType::OCCUPIED);
  EXPECT_GT(cell.occupied_clear_deadline, 2.40);
  expect_fused(trail, true);
  expect_fused(parked, false);
  expect_fused(prior, false);
  expect_fused(cliff, false);

  // This box is under the extraction height and inside the six-cell dilation.
  PointCloud low_scan = steady;
  addWall(low_scan, -0.075, 0.075, -0.825, -0.675, -0.345, -0.215, 0.05, 0.04);
  const Eigen::Vector3d low_trail(0.025, -0.775, 0.);
  scan(3.00, low_scan);
  expect_fused(low_trail, false);
  EXPECT_EQ(map.foregroundAtWorld(low_trail.x(), low_trail.y()), 0U);
  CellData low_cell;
  ASSERT_TRUE(map.queryCellAtWorld(low_trail.x(), low_trail.y(), low_cell));
  EXPECT_DOUBLE_EQ(low_cell.foreground_last_hit_time, 3.00);
  scan(3.26, steady);
  expect_fused(low_trail, true);
  expect_fused(prior, false);
}

TEST(RogMapV2TerrainTest, SlidingScanProjectsInteriorHitsAndDecayWithHold)
{
  auto cfg = makeBaseConfig();
  cfg.map_sliding_thresh = 0.05;
  cfg.layer_obstacle_hold_time = 1.5;
  TestableROGMap incremental(cfg);
  cfg.dirty_column_en = false;
  TestableROGMap reference(cfg);
  PointCloud background, obstacle;
  addPoint(background, -1.0, 0.025, -0.3);
  addWall(obstacle, 0.96, 1.10, -0.09, 0.09, -0.30, 0.15);
  const Eigen::Vector3d probe(1.025, 0.025, 0.0);
  const auto scan = [&](double time, double x, const PointCloud & cloud, uint8_t sources) {
    SCOPED_TRACE(time);
    Pose pose(Vec3f(x, 0.025, 0.025), super_utils::Quatf::Identity());
    for (auto * map : {&incremental, &reference}) {
      map->setNow(time);
      map->updateMap(cloud, pose);
      const auto live = std::dynamic_pointer_cast<QueryAdapter>(map->getQueryInterface());
      ASSERT_TRUE(live);
      const auto result = live->query(probe);
      ASSERT_TRUE(result.ok);
      EXPECT_EQ(result.distance <= 0., sources != 0);
      const auto field = live->snapshot();
      unsigned int mx, my;
      ASSERT_TRUE(live->worldToMap(probe.x(), probe.y(), mx, my));
      EXPECT_EQ(field->obstacle_sources.at(my * field->width + mx), sources);
    }
    EXPECT_EQ(incremental.projectionLayer().mask(), reference.projectionLayer().mask());
  };
  scan(1.0, 0.025, background, 0);
  scan(1.1, 0.125, obstacle, obstacle_source::kLive);
  EXPECT_EQ(incremental.lastStats().projection_refresh_reason, "dirty_update");
  scan(2.2, 0.225, background, obstacle_source::kLive | obstacle_source::kHeld);
  scan(3.6, 0.325, background, obstacle_source::kLive | obstacle_source::kHeld);
  scan(3.8, 0.025, background, 0);
}

TEST(RogMapV2TerrainTest, RepeatedHitsRefreshForegroundAndSubVoxelRange)
{
  auto cfg = makeBaseConfig();
  cfg.raycasting_en = false;
  TestableROGMap map(cfg);
  Pose pose(Vec3f::Zero(), super_utils::Quatf::Identity());
  for (int i = 0; i < 8; ++i) {
    PointCloud cloud;
    addWall(cloud, 0.96, 1.10, -0.09, 0.09, -0.30, 0.15);
    addPoint(cloud, 1.525, 0.025, -0.335 + 0.0008 * i);
    map.setNow(1.0 + 0.1 * i);
    map.updateMap(cloud, pose);
  }
  CellData wall, surface;
  ASSERT_TRUE(map.queryCellAtWorld(1.025, 0.025, wall));
  ASSERT_TRUE(map.queryCellAtWorld(1.525, 0.025, surface));
  EXPECT_NEAR(wall.last_hit_time, 1.7, 1.e-5);
  EXPECT_EQ(map.foregroundAtWorld(1.025, 0.025), 1U);
  EXPECT_NEAR(surface.ground_z_max, -0.3294, 0.0003);

  PointCloud background;
  addPoint(background, -1.0, 0.025, -0.3);
  map.setNow(2.21);
  map.updateMap(background, pose);
  EXPECT_EQ(map.foregroundAtWorld(1.025, 0.025), 0U);
  EXPECT_LT(map.getQueryInterface()->query({1.025, 0.025, 0.}).distance, 0.);
}

TEST(RogMapV2TerrainTest, EpochResetWithdrawsFieldUntilNextObservation)
{
  TestableROGMap map(makeBaseConfig());
  const auto live = map.getQueryInterface();
  const Eigen::Vector3d probe(1.025, 0.025, 0.0);
  Pose pose(Vec3f::Zero(), super_utils::Quatf::Identity());
  PointCloud wall, background;
  addWall(wall, 0.96, 1.10, -0.09, 0.09, -0.30, 0.15);
  addPoint(background, -1.0, 0.025, -0.3);
  map.updateMap(wall, pose);
  const auto old = live->query(probe);
  ASSERT_TRUE(old.ok);
  ASSERT_LT(old.distance, 0.);
  map.resetForFrontendEpoch();
  EXPECT_EQ(live->query(probe).status, QueryStatus::SNAPSHOT_INVALID);
  EXPECT_EQ(live->sizeX(), 0U);
  map.setNow(2.0);
  map.updateMap(background, pose);
  const auto fresh = live->query(probe);
  ASSERT_TRUE(fresh.ok);
  EXPECT_GT(fresh.field_sequence, old.field_sequence);
  EXPECT_GT(fresh.distance, 0.321);
}

TEST(RogMapV2TerrainTest, FloatingRoofUsesMeasuredClearanceWhenFloorLeaves)
{
  ProjectionLayer incremental, reference;
  ProjectionLayerConfig config;
  config.mask_filter_en = false;
  config.hysteresis_en = false;
  bool floor_visible = true;
  const auto scan = [&](int x, int y, ColumnVerticalProfile & p) {
    if (y != 3 || (x != 3 && !(floor_visible && x == 2))) {
      return;
    }
    p.occupied_count = p.num_runs = 1;
    const float height = x == 3 ? 0.30f : 0.0f;
    p.runs[0].z_min_exact = p.runs[0].z_max_exact = height;
    p.occupied_z_min_abs = p.occupied_z_max_abs = height;
    if (x == 3) {
      p.free_count = p.free_below_first_occ = 2;
      p.min_free_z = 0.175f;
    }
  };
  const Eigen::Vector2d origin = Eigen::Vector2d::Zero();
  incremental.updateFullTerrain3D(7, 7, 0.05, origin, 1., config, scan);
  ASSERT_EQ(incremental.cells()[24].terrain, TerrainType::TUNNEL);
  TestableROGMap map(makeBaseConfig());
  ASSERT_TRUE(incremental.cells()[24].col_flags & col_flags::kHasFloatingRoof);
  EXPECT_TRUE(std::isnan(map.project(incremental)->ground_z[24]));
  floor_visible = false;
  incremental.updateDirtyTerrain3D(7, 7, 0.05, origin, 2., config, scan, {23}, false);
  reference.updateFullTerrain3D(7, 7, 0.05, origin, 2., config, scan);
  EXPECT_EQ(incremental.mask(), reference.mask());
  EXPECT_EQ(incremental.cells()[24].terrain, TerrainType::OBSTACLE);
  EXPECT_NEAR(incremental.cells()[24].tunnel_clearance, 0.15, 1.e-6);
  config.mask_filter_en = true;
  config.denoise_occ_max = 0;
  reference.updateFullTerrain3D(7, 7, 0.05, origin, 3., config, scan);
  ASSERT_EQ(reference.cells()[24].terrain, TerrainType::OBSTACLE);
  ASSERT_NE(reference.mask()[24], 0U);
  EXPECT_EQ(static_cast<TerrainType>(map.project(reference)->terrain_types[24]), TerrainType::UNKNOWN);
}

TEST(RogMapV2TerrainTest, SplitRoofNeedsMeasuredAirAndSurroundingRamp)
{
  ProjectionLayer layer;
  ProjectionLayerConfig config;
  config.mask_filter_en = config.hysteresis_en = false;
  const Eigen::Vector2d origin = Eigen::Vector2d::Zero();
  int consecutive = 4;
  bool adjacent_tunnel = true;
  bool missing_floor = false;
  float underside = .42f;
  float step = 0.f;
  const auto scan = [&](int x, int y, ColumnVerticalProfile & p) {
    if (missing_floor && x == 2 && y == 3) {
      return;
    }
    const bool center = x == 3 && y == 3;
    const float floor = .15f + (y - 3) * .0125f + (x == 4 ? step : 0.f);
    const float lower = center ? underside : floor;
    p.runs[0].z_min_exact = p.runs[0].z_max_exact = p.occupied_z_min_abs = lower;
    p.occupied_z_max_abs = lower;
    p.occupied_count = p.num_runs = 1;
    if (center || (adjacent_tunnel && x == 3 && y == 2)) {
      p.occupied_count = p.num_runs = 2;
      p.free_count = 4;
      p.runs[0].z_idx_top = center ? 8 : 2;
      p.runs[1].z_idx_bot = center ? 10 : 8;
      p.runs[1].z_min_exact = p.runs[1].z_max_exact = p.occupied_z_max_abs =
        center ? underside + .1f : .42f;
      p.runs[0].free_above_to_next = center ? 0 : 4;
      p.free_below_first_occ = center ? 4 : 0;
      p.contiguous_free_below_first_occ = center ? consecutive : 0;
    }
  };
  layer.updateFullTerrain3D(7, 7, .05, origin, 1., config, scan);
  ASSERT_EQ(layer.cells()[24].terrain, TerrainType::TUNNEL);
  EXPECT_NEAR(layer.cells()[24].tunnel_clearance, .2575, 1.e-5);
  double stamp = 1.;
  const auto blocked = [&](int id) {
    layer.updateDirtyTerrain3D(7, 7, .05, origin, ++stamp, config, scan, {id}, false);
    EXPECT_EQ(layer.cells()[24].terrain, TerrainType::OBSTACLE);
    EXPECT_EQ(layer.mask()[24], 0U);
  };
  missing_floor = true;
  blocked(23);
  missing_floor = false;
  layer.updateFullTerrain3D(7, 7, .05, origin, ++stamp, config, scan);
  adjacent_tunnel = false;
  blocked(17);
  adjacent_tunnel = true;
  step = .05f;
  layer.updateFullTerrain3D(7, 7, .05, origin, ++stamp, config, scan);
  EXPECT_EQ(layer.mask()[24], 0U);
  step = 0.f;
  layer.updateFullTerrain3D(7, 7, .05, origin, ++stamp, config, scan);
  consecutive = 3;
  blocked(24);
  consecutive = 4;
  underside = .31f;
  blocked(24);
}

TEST(RogMapV2TerrainTest, TrailingEdgeRefitsWhenLowerNeighborLeaves)
{
  ProjectionLayer incremental, reference;
  ProjectionLayerConfig config;
  config.mask_filter_en = false;
  config.hysteresis_en = false;
  int offset = 0;
  const auto scan = [&](int x, int, ColumnVerticalProfile & p) {
    p.occupied_count = p.num_runs = 1;
    const float z = (x + offset == 0) ? 0.f : 0.05f;
    p.runs[0].z_min_exact = p.runs[0].z_max_exact = z;
    p.occupied_z_min_abs = p.occupied_z_max_abs = z;
  };
  incremental.updateFullTerrain3D(9, 9, .05, Eigen::Vector2d::Zero(), 1., config, scan);
  ASSERT_EQ(incremental.cells()[4 * 9 + 1].terrain, TerrainType::CLIFF_EDGE);
  offset = 1;
  const Eigen::Vector2d origin(.05, 0.);
  const auto slide = incremental.syncSlidingWindow(9, 9, .05, {1, 0}, origin, config);
  ASSERT_FALSE(slide.full_refresh_required);
  incremental.updateDirtyTerrain3D(9, 9, .05, origin, 2., config, scan, slide.dirty_columns, false);
  reference.updateFullTerrain3D(9, 9, .05, origin, 2., config, scan);
  EXPECT_EQ(incremental.mask(), reference.mask());
  EXPECT_EQ(incremental.cells()[4 * 9].terrain, TerrainType::FLAT_GROUND);
}

TEST(RogMapV2TerrainTest, MovingAlongSlopePreservesCorridorClearance)
{
  auto cfg = makeBaseConfig();
  cfg.layer_obstacle_hold_time = 1.5;
  cfg.map_sliding_thresh = 0.05;
  TestableROGMap incremental(cfg);
  cfg.dirty_column_en = false;
  TestableROGMap reference(cfg);
  const double slope = std::tan(16. * M_PI / 180.);
  PointCloud cloud;
  for (int ix = -20; ix <= 30; ++ix) {
    const double x = (ix + .5) * cfg.resolution;
    const double floor = -0.32 + slope * x;
    for (int iy = -7; iy <= 6; ++iy) {
      addPoint(cloud, x, (iy + .5) * cfg.resolution, floor);
    }
    for (double y : {-0.375, 0.375}) {
      addWall(cloud, x, x, y, y, floor, floor + .30);
    }
  }
  for (int i = 0; i < 12; ++i) {
    const double x = .025 + i * .06;
    const Pose pose(Vec3f(x, .025, slope * x), super_utils::Quatf::Identity());
    for (auto * map : {&incremental, &reference}) {
      map->setNow(1. + .1 * i);
      map->updateMap(cloud, pose);
      CellData ramp;
      ASSERT_TRUE(map->queryCellAtWorld(x + .3, 0., ramp));
      EXPECT_EQ(ramp.terrain, TerrainType::SLOPE);
      const auto result = map->getQueryInterface()->query({x + .3, 0., 0.});
      ASSERT_TRUE(result.ok);
      EXPECT_GT(result.distance, .321);
      EXPECT_NEAR(result.distance, .375, .03);
    }
    EXPECT_EQ(incremental.projectionLayer().mask(), reference.projectionLayer().mask());
  }
}

TEST(RogMapV2TerrainTest, IncrementalDirtyAndParallelRaycastConsistency)
{
  auto cfg_dirty = makeBaseConfig(false, true);
  auto cfg_full = makeBaseConfig(false, false);
  auto cfg_par = makeBaseConfig(true, true);

  TestableROGMap map_dirty(cfg_dirty);
  TestableROGMap map_full(cfg_full);
  TestableROGMap map_par(cfg_par);

  PointCloud cloud1;
  addFlatPatch(cloud1, -2.5, 1.49, -2.5, 2.5, -0.32);
  addFlatPatch(cloud1, 1.51, 2.5, -2.5, 2.5, -0.27);
  addWall(cloud1, -1.5, -1.2, -0.5, 0.5, -0.32, 0.30, 0.025, 0.025);

  Pose pose1(Vec3f(0.0, 0.0, 0.0), super_utils::Quatf::Identity());
  for (int i = 0; i < 2; ++i) {
    const double t = 1.0 + i * 0.1;
    map_dirty.setNow(t);
    map_full.setNow(t);
    map_par.setNow(t);
    map_dirty.updateMap(cloud1, pose1);
    map_full.updateMap(cloud1, pose1);
    map_par.updateMap(cloud1, pose1);
  }

  // Now add a small localized obstacle so dirty-column incremental path actually triggers
  PointCloud cloud2 = cloud1;
  addWall(cloud2, 0.50, 0.65, 0.50, 0.65, -0.30, 0.10, 0.025, 0.025);
  map_dirty.setNow(1.3);
  map_full.setNow(1.3);
  map_par.setNow(1.3);
  map_dirty.updateMap(cloud2, pose1);
  map_full.updateMap(cloud2, pose1);
  map_par.updateMap(cloud2, pose1);

  EXPECT_EQ(map_dirty.lastStats().projection_refresh_reason, "dirty_update");

  const auto & c_dirty = map_dirty.projectionLayer().cells();
  const auto & c_full = map_full.projectionLayer().cells();
  const auto & c_par = map_par.projectionLayer().cells();
  ASSERT_EQ(c_dirty.size(), c_full.size());
  ASSERT_EQ(c_par.size(), c_full.size());

  int mismatch_dirty = 0;
  int mismatch_par = 0;
  for (size_t i = 0; i < c_full.size(); ++i) {
    if (c_dirty[i].mask != c_full[i].mask || c_dirty[i].terrain != c_full[i].terrain) {
      ++mismatch_dirty;
    }
    if (c_par[i].mask != c_full[i].mask || c_par[i].terrain != c_full[i].terrain) {
      ++mismatch_par;
    }
  }
  EXPECT_EQ(mismatch_dirty, 0);
  EXPECT_EQ(mismatch_par, 0);
}

}  // namespace
}  // namespace rog_map
