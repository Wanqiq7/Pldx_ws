#pragma once

#include "icp_relocalization/localization_state_machine.hpp"
#include "icp_relocalization/point_to_plane_registration.hpp"
#include "icp_relocalization/scan_context.hpp"
#include "icp_relocalization/se3_math.hpp"

#include <optional>
#include <string>
#include <vector>

namespace icp_relocalization::v2 {

struct RelocalizationConfig
{
  double suspect_search_radius{8.0};
  double lost_search_radius{12.0};
  double descriptor_distance_limit{0.85};
  int max_candidates{15};
  int global_fallback_candidates{10};
  int yaw_sweep_count{6};
  std::vector<double> cold_start_region_bounds;  // Optional [min_x, max_x, min_y, max_y]
};

struct RelocalizationRequest
{
  LocalizationStatus status{LocalizationStatus::Initializing};
  Cloud::ConstPtr source_local;
  Eigen::Matrix4d T_odom_body{Eigen::Matrix4d::Identity()};
  std::optional<Eigen::Matrix4d> last_trusted_map_body;
  std::optional<Eigen::Matrix4d> startup_hint_map_body;
  bool force_startup_hint_only{false};
  double source_information_scale{1.0};
};

struct RelocalizationOutcome
{
  bool success{false};
  Eigen::Matrix4d T_map_body{Eigen::Matrix4d::Identity()};
  Eigen::Matrix4d T_map_odom{Eigen::Matrix4d::Identity()};
  Matrix6d covariance_local{Matrix6d::Identity() * 0.01};
  RegistrationResult best_registration;
  double best_descriptor_distance{std::numeric_limits<double>::infinity()};
  int matched_keyframe_index{-1};
  int tried_verifications{0};
  int outside_radius{0};
  std::string source_label;
};

struct YawSweepSchedule
{
  std::vector<int> primary_offsets;
  std::vector<int> fallback_offsets;
};

YawSweepSchedule makeYawSweepSchedule(int samples, bool has_trusted_seed);

class GlobalRelocalizer
{
public:
  GlobalRelocalizer(const PointToPlaneRegistration & registration,
    const ScanContextIndex & scan_context,
    const RelocalizationConfig & config = RelocalizationConfig{});

  void configure(const RelocalizationConfig & config);

  RelocalizationOutcome run(const RelocalizationRequest & request) const;

private:
  struct Hypothesis
  {
    int keyframe_index{-1};
    double descriptor_distance{std::numeric_limits<double>::infinity()};
    Eigen::Matrix4d seed_T_map_body{Eigen::Matrix4d::Identity()};
    std::string label;
  };

  bool evaluateBatch(const RelocalizationRequest & request,
    const std::vector<Hypothesis> & hypotheses,
    RelocalizationOutcome * best_out) const;

  std::vector<Hypothesis> buildHypothesesFromCandidates(const std::vector<PlaceCandidate> & candidates,
    const Eigen::Matrix4d & T_level_body,
    const std::vector<int> & yaw_offsets,
    const std::string & prefix) const;

  const PointToPlaneRegistration & registration_;
  const ScanContextIndex & scan_context_;
  RelocalizationConfig config_;
};

}  // namespace icp_relocalization::v2
