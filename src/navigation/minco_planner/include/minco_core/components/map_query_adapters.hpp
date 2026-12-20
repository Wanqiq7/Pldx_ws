#ifndef MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_
#define MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_

#include "minco_core/header.hpp"

#include <Eigen/Geometry>
#include <optional>

namespace rog_map {
struct MapSnapshot;
}

namespace minco_planner {

// A single computation uses one immutable field and one transform in both directions.
struct PlanningQuery
{
  std::shared_ptr<rog_map::MapQueryInterface> query;
  std::shared_ptr<const rog_map::MapSnapshot> field;
  Eigen::Isometry3d toField{Eigen::Isometry3d::Identity()};

  // First terminal subdivision that could not certify clearance, in field coordinates.
  struct UncertifiedBox
  {
    Eigen::Vector2d low, high;
  };

  // Verify the part of a global edge that overlaps the local observation window.
  bool edgeClear(const Eigen::Vector3d & a,
    const Eigen::Vector3d & b,
    double clearance,
    std::optional<UncertifiedBox> * failure = nullptr) const;

  static PlanningQuery capture(const std::shared_ptr<rog_map::MapQueryInterface> & source);
};

class FrameAwareRogQuery : public rog_map::MapQueryInterface
{
public:
  FrameAwareRogQuery(std::shared_ptr<rog_map::MapQueryInterface> raw,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::string planning_frame,
    std::string rog_frame,
    rclcpp::Logger logger);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override;
  unsigned int sizeY() const override;
  double resolution() const override;
  double originX() const override;
  double originY() const override;
  uint8_t value(unsigned int mx, unsigned int my) const override;
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;

  PlanningQuery capture() const;

private:
  std::optional<Eigen::Isometry3d> pinnedTransform_;
  bool transformPlanningToRog(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;
  bool transformRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;
  bool rotateRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;

  std::shared_ptr<rog_map::MapQueryInterface> raw_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string planning_frame_;
  std::string rog_frame_;
  rclcpp::Logger logger_;
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_
