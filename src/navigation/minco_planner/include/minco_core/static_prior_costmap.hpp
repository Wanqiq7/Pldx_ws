#ifndef MINCO_PLANNER__STATIC_PRIOR_COSTMAP_HPP_
#define MINCO_PLANNER__STATIC_PRIOR_COSTMAP_HPP_

#include "minco_core/cost_values.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rog_map/map_query_interface.hpp"

#include <builtin_interfaces/msg/time.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace minco_planner {

// Standalone static prior grid + one-shot Euclidean distance inflation.
// Replaces Nav2 map_server + nav2_costmap_2d StaticLayer/InflationLayer for
// global A*/Smac search and RViz /map + /global_costmap/costmap publishing.
class StaticPriorCostmap : public rog_map::MapQueryInterface
{
public:
  StaticPriorCostmap() = default;

  StaticPriorCostmap(unsigned int size_x,
    unsigned int size_y,
    double resolution,
    double origin_x,
    double origin_y,
    uint8_t default_value = cost_values::FREE_SPACE,
    double origin_yaw = 0.0);

  static std::shared_ptr<StaticPriorCostmap> loadFromYaml(const std::string & yaml_path,
    double inscribed_radius,
    double inflation_radius,
    double cost_scaling_factor,
    bool track_unknown_space = true,
    const std::string & pgm_path = "");

  void setCost(unsigned int mx, unsigned int my, uint8_t cost);
  uint8_t getCost(unsigned int mx, unsigned int my) const;

  // Apply one-shot Euclidean distance inflation around LETHAL_OBSTACLE cells.
  void inflate(double inscribed_radius,
    double inflation_radius,
    double cost_scaling_factor,
    bool inflate_unknown = false);

  nav_msgs::msg::OccupancyGrid toRawOccupancyGrid(
    const builtin_interfaces::msg::Time & stamp, const std::string & frame_id) const;

  nav_msgs::msg::OccupancyGrid toInflatedOccupancyGrid(
    const builtin_interfaces::msg::Time & stamp, const std::string & frame_id) const;

  // rog_map::MapQueryInterface
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override { return size_x_; }
  unsigned int sizeY() const override { return size_y_; }
  double resolution() const override { return resolution_; }
  double originX() const override { return origin_x_; }
  double originY() const override { return origin_y_; }
  double originYaw() const { return origin_yaw_; }
  uint8_t value(unsigned int mx, unsigned int my) const override;
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;

private:
  unsigned int size_x_{0u};
  unsigned int size_y_{0u};
  double resolution_{0.0};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double origin_yaw_{0.0};
  double cos_origin_yaw_{1.0};
  double sin_origin_yaw_{0.0};
  bool has_origin_yaw_{false};

  // Row-major in map frame (my * size_x_ + mx, my=0 at origin_y_).
  std::vector<int8_t> raw_occupancy_;
  std::vector<uint8_t> costs_;
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__STATIC_PRIOR_COSTMAP_HPP_
