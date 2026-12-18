#include "rog_map_ros/foreground_observation.hpp"
#include <gtest/gtest.h>

TEST(CurrentHits, OldOccupiedColumnWithoutFreshReturnsDoesNotMoveTheTarget)
{
  std::vector<rog_map::CellData> cells(4);
  cells[0].terrain = rog_map::TerrainType::SLOPE;
  cells[0].ground_z = 1.0;
  std::vector<uint8_t> mask{0, 1, 1, 0};
  std::vector<Eigen::Vector3f> points{{.1f, .1f, 1.3f}, {1.2f, .1f, 1.01f}, {1.2f, .1f, 1.4f}};
  auto obs = rog_map::currentHits(points, cells, mask, {0, 0}, 2, 1., .06, 1.2, {0, 0, 1.25});
  ASSERT_EQ(obs.hits.size(), 1u);
  EXPECT_NEAR(obs.hits[0].z(), 1.4, 1.e-5);
  EXPECT_TRUE(rog_map::currentHits({}, cells, mask, {0, 0}, 2, 1., .06, 1.2, {0, 0, 1.25}).hits.empty());
}
