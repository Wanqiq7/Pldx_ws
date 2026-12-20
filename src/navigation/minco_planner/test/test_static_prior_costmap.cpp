#include "minco_core/static_prior_costmap.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>

namespace minco_planner {
namespace {

TEST(StaticPriorCostmap, InflatesLethalObstacleWithInscribedAndExponentialDecay)
{
  StaticPriorCostmap costmap(40, 40, 0.1, 0.0, 0.0);
  costmap.setCost(20, 20, cost_values::LETHAL_OBSTACLE);
  costmap.inflate(0.20, 0.80, 6.0);

  EXPECT_EQ(costmap.value(20, 20), cost_values::LETHAL_OBSTACLE);
  // 0.1 m and 0.2 m away are within inscribed radius -> 253
  EXPECT_EQ(costmap.value(21, 20), cost_values::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(costmap.value(22, 20), cost_values::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_FALSE(costmap.isFree(22, 20));
  // 0.3 m away -> strictly between 1 and 252, and monotonically decaying
  const uint8_t c3 = costmap.value(23, 20);
  const uint8_t c5 = costmap.value(25, 20);
  EXPECT_GT(c3, 0u);
  EXPECT_LT(c3, cost_values::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_GT(c3, c5);
  EXPECT_TRUE(costmap.isFree(23, 20));
  // Beyond inflation_radius (0.9 m) -> FREE_SPACE
  EXPECT_EQ(costmap.value(29, 20), cost_values::FREE_SPACE);
}

TEST(StaticPriorCostmap, LoadsStandardYamlPgmAndPreservesMapRowOrder)
{
  const auto temp_dir = std::filesystem::temp_directory_path() / "test_static_prior_costmap";
  std::filesystem::create_directories(temp_dir);
  const auto pgm_path = temp_dir / "map.pgm";
  const auto yaml_path = temp_dir / "map.yaml";

  // 4x3 P2 PGM:
  // Top image row (my=2): obstacle at col 0 (0), free (254), unknown (205), free (254)
  // Mid image row (my=1): all free (254)
  // Bot image row (my=0): free (254), free (254), free (254), obstacle at col 3 (0)
  {
    std::ofstream pgm(pgm_path);
    pgm << "P2\n4 3\n255\n"
        << "0 254 205 254\n"
        << "254 254 254 254\n"
        << "254 254 254 0\n";
  }
  {
    std::ofstream yaml(yaml_path);
    yaml << "image: map.pgm\n"
         << "resolution: 0.5\n"
         << "origin: [-1.0, -2.0, 0.0]\n"
         << "negate: 0\n"
         << "occupied_thresh: 0.65\n"
         << "free_thresh: 0.15\n";
  }

  auto map = StaticPriorCostmap::loadFromYaml(yaml_path.string(), 0.0, 0.0, 1.0, true);
  ASSERT_NE(map, nullptr);
  EXPECT_EQ(map->sizeX(), 4u);
  EXPECT_EQ(map->sizeY(), 3u);
  EXPECT_DOUBLE_EQ(map->resolution(), 0.5);
  EXPECT_DOUBLE_EQ(map->originX(), -1.0);
  EXPECT_DOUBLE_EQ(map->originY(), -2.0);

  EXPECT_EQ(map->value(0, 2), cost_values::LETHAL_OBSTACLE);
  EXPECT_EQ(map->value(2, 2), cost_values::NO_INFORMATION);
  EXPECT_EQ(map->value(3, 0), cost_values::LETHAL_OBSTACLE);
  EXPECT_EQ(map->value(1, 1), cost_values::FREE_SPACE);

  const auto raw_grid = map->toRawOccupancyGrid(builtin_interfaces::msg::Time{}, "map");
  EXPECT_EQ(raw_grid.info.width, 4u);
  EXPECT_EQ(raw_grid.info.height, 3u);
  EXPECT_EQ(raw_grid.data[2 * 4 + 0], 100);
  EXPECT_EQ(raw_grid.data[2 * 4 + 2], -1);
  EXPECT_EQ(raw_grid.data[0 * 4 + 3], 100);
  EXPECT_EQ(raw_grid.data[1 * 4 + 1], 0);

  std::filesystem::remove_all(temp_dir);
}

}  // namespace
}  // namespace minco_planner
