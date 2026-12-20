#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <rog_map/query_adapter.hpp>

namespace {
using namespace rog_map;

struct Corridor : testing::TestWithParam<InterpolationMode>
{
  static constexpr int n = 17;
  std::shared_ptr<DynamicLayer> field = std::make_shared<DynamicLayer>();
  std::shared_ptr<MapSnapshot> snap = std::make_shared<MapSnapshot>();
  QueryAdapter adapter;

  void load(bool blocked = false)
  {
    std::vector<uint8_t> mask(n * n, 1);
    for (int i = 0; i < n; ++i) {
      mask[i * n + 1] = mask[i * n + 15] = 0;
      if (blocked)
        mask[8 * n + i] = 0;
    }
    snap->origin_x = -2.125;
    snap->origin_y = 3.05;
    snap->resolution = 0.05;
    snap->width = snap->height = n;
    snap->interpolation = GetParam();
    snap->values.assign(n * n, 0);
    field->update(n, n, .05, {snap->origin_x, snap->origin_y}, mask, 0., 3., -1., true, GetParam());
    snap->distances = field->distances();
    adapter.update(snap, field);
  }

  Eigen::Vector3d point(int x, int y)
  {
    double wx, wy;
    adapter.mapToWorld(x, y, wx, wy);
    return {wx, wy, 0.};
  }
};

TEST_P(Corridor, SampleEveryCellIncludingLastRowAndColumn)
{
  load();
  for (int y = 0; y < n; ++y) {
    for (int x = 0; x < n; ++x) {
      const auto p = point(x, y);
      const auto sample = adapter.query(p);
      ASSERT_TRUE(sample.ok);
      double d;
      Eigen::Vector3d g;
      field->evaluate(p, d, g);
      EXPECT_NEAR(sample.distance, snap->distances[y * n + x], 1e-8);
      EXPECT_NEAR(sample.distance, d, 1e-8);
      EXPECT_TRUE(sample.gradient.isApprox(g, 1e-7));
    }
  }
}

TEST_P(Corridor, ClearanceAndCrossBarrier)
{
  load();
  EXPECT_NEAR(adapter.query(point(8, 8)).distance, .35, 1e-7);
  EXPECT_LT(adapter.query(point(7, 8)).distance, .321);
  EXPECT_LT(adapter.query(point(9, 8)).distance, .321);
  load(true);
  for (int x = 0; x < n; ++x) {
    EXPECT_LT(adapter.query(point(x, 8)).distance, 0.);
  }
}

TEST_P(Corridor, OutsideAndEdge)
{
  load();
  Eigen::Vector3d p = point(0, 6);
  p.x() -= .02;
  EXPECT_TRUE(adapter.query(p).ok);
  EXPECT_EQ(adapter.query(p).gradient.x(), 0.);
  p.x() -= .01;
  EXPECT_EQ(adapter.query(p).status, QueryStatus::OUT_OF_MAP);
  p = point(16, 16);
  p.y() += .03;
  EXPECT_EQ(adapter.query(p).status, QueryStatus::OUT_OF_MAP);
}

INSTANTIATE_TEST_SUITE_P(
  Interpolation, Corridor, testing::Values(InterpolationMode::BILINEAR, InterpolationMode::QUADRATIC));
}  // namespace
