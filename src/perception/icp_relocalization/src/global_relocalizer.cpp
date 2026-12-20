#include "icp_relocalization/global_relocalizer.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>

namespace icp_relocalization::v2 {

YawSweepSchedule makeYawSweepSchedule(const int samples, const bool has_trusted_seed)
{
  const int count = std::max(1, samples);
  std::vector<int> symmetric;
  symmetric.reserve(static_cast<std::size_t>(count));
  symmetric.push_back(0);
  for (int step = 1; static_cast<int>(symmetric.size()) < count; ++step) {
    symmetric.push_back(step);
    if (static_cast<int>(symmetric.size()) >= count) {
      break;
    }
    if (count % 2 == 0 && step == count / 2) {
      continue;
    }
    symmetric.push_back(-step);
  }

  YawSweepSchedule out;
  if (!has_trusted_seed) {
    out.primary_offsets = std::move(symmetric);
    return out;
  }
  out.primary_offsets = {0};
  out.fallback_offsets.assign(symmetric.begin() + 1, symmetric.end());
  return out;
}

GlobalRelocalizer::GlobalRelocalizer(const PointToPlaneRegistration & registration,
  const ScanContextIndex & scan_context,
  const RelocalizationConfig & config)
: registration_(registration), scan_context_(scan_context), config_(config)
{
}

void GlobalRelocalizer::configure(const RelocalizationConfig & config)
{
  config_ = config;
}

std::vector<GlobalRelocalizer::Hypothesis> GlobalRelocalizer::buildHypothesesFromCandidates(
  const std::vector<PlaceCandidate> & candidates,
  const Eigen::Matrix4d & T_level_body,
  const std::vector<int> & yaw_offsets,
  const std::string & prefix) const
{
  std::vector<Hypothesis> hypotheses;
  const int sweep_count = std::max(1, config_.yaw_sweep_count);
  const double yaw_step = (2.0 * kPi) / static_cast<double>(sweep_count);
  hypotheses.reserve(candidates.size() * yaw_offsets.size());

  for (const auto & cand : candidates) {
    if (config_.descriptor_distance_limit > 0.0 &&
        cand.descriptor_distance > config_.descriptor_distance_limit) {
      continue;
    }
    const Eigen::Vector3d pos = cand.keyframe_pose.block<3, 1>(0, 3);
    for (const int offset : yaw_offsets) {
      const double sample_yaw = normalizeAngle(cand.yaw_seed_rad + static_cast<double>(offset) * yaw_step);
      // T_map_level = yawGuess(sample_yaw, pos), and T_level_body removes body roll/pitch.
      // Thus T_map_body_seed = T_map_level * T_level_body preserves gravity alignment!
      const Eigen::Matrix4d seed_T_map_body = yawGuess(sample_yaw, pos) * T_level_body;
      Hypothesis h;
      h.keyframe_index = cand.keyframe_index;
      h.descriptor_distance = cand.descriptor_distance;
      h.seed_T_map_body = seed_T_map_body;
      std::ostringstream oss;
      oss << prefix << "_kf" << cand.keyframe_index << "_off" << offset;
      h.label = oss.str();
      hypotheses.push_back(std::move(h));
    }
  }
  return hypotheses;
}

bool GlobalRelocalizer::evaluateBatch(const RelocalizationRequest & request,
  const std::vector<Hypothesis> & hypotheses,
  RelocalizationOutcome * best_out) const
{
  if (hypotheses.empty()) {
    return false;
  }

  std::vector<RegistrationResult> results(hypotheses.size());

#pragma omp parallel for schedule(dynamic)
  for (std::size_t i = 0; i < hypotheses.size(); ++i) {
    results[i] = registration_.align(*request.source_local,
      hypotheses[i].seed_T_map_body,
      request.source_information_scale,
      /*force_coarse=*/true);
  }

  best_out->tried_verifications += static_cast<int>(hypotheses.size());

  bool batch_found = false;
  // Deterministic reduction in exact candidate order, independent of thread schedule.
  for (std::size_t i = 0; i < hypotheses.size(); ++i) {
    const auto & reg = results[i];
    if (!reg.anchorValid()) {
      continue;
    }
    // A local keyframe can converge to the other side of a symmetric arena.
    // Filter the fitted body position before ranking, including fallback seeds.
    if (request.status != LocalizationStatus::Initializing && request.last_trusted_map_body) {
      const double radius = request.status == LocalizationStatus::Suspect ? config_.suspect_search_radius
                                                                          : config_.lost_search_radius;
      const Eigen::Vector2d offset =
        reg.T_map_source.block<2, 1>(0, 3) - request.last_trusted_map_body->block<2, 1>(0, 3);
      if (radius > 0. && offset.squaredNorm() > radius * radius) {
        ++best_out->outside_radius;
        continue;
      }
    }
    if (!best_out->success || betterRegistrationResult(reg, best_out->best_registration)) {
      best_out->success = true;
      best_out->T_map_body = reg.T_map_source;
      best_out->T_map_odom = reg.T_map_source * poseInverse(request.T_odom_body);
      best_out->covariance_local = reg.measurement_information.covariance_local;
      best_out->best_registration = reg;
      best_out->best_descriptor_distance = hypotheses[i].descriptor_distance;
      best_out->matched_keyframe_index = hypotheses[i].keyframe_index;
      best_out->source_label = hypotheses[i].label;
      batch_found = true;
    }
  }
  return batch_found;
}

RelocalizationOutcome GlobalRelocalizer::run(const RelocalizationRequest & request) const
{
  RelocalizationOutcome out;
  if (!registration_.ready() || !request.source_local || request.source_local->empty()) {
    return out;
  }

  // 1. Optional startup_hint verification (only when explicitly enabled).
  if (request.status == LocalizationStatus::Initializing && request.startup_hint_map_body.has_value()) {
    Hypothesis h;
    h.keyframe_index = -1;
    h.descriptor_distance = 0.0;
    h.seed_T_map_body = *request.startup_hint_map_body;
    h.label = "startup_hint";
    if (evaluateBatch(request, {h}, &out)) {
      return out;
    }
    if (request.force_startup_hint_only) {
      return out;
    }
  }

  const Eigen::Matrix4d T_level_body = scan_context_.config().level_with_odom_roll_pitch
                                         ? levelFromBodyTransform(request.T_odom_body)
                                         : Eigen::Matrix4d::Identity();

  // 1B. Direct verification around last trusted map pose during SUSPECT/LOST recovery.
  // When the robot brakes for an online reset, its true pose remains close to last_trusted_map_body,
  // so coarse-to-fine verification locks back on directly without symmetric-arena ambiguity.
  if (request.status != LocalizationStatus::Initializing && request.last_trusted_map_body.has_value()) {
    const Eigen::Vector3d trusted_pos = request.last_trusted_map_body->block<3, 1>(0, 3);
    const double trusted_yaw = yawFromMatrix(*request.last_trusted_map_body);
    Hypothesis h;
    h.keyframe_index = -1;
    h.descriptor_distance = 0.0;
    h.seed_T_map_body = yawGuess(trusted_yaw, trusted_pos) * T_level_body;
    h.label = "trusted_prior";
    if (evaluateBatch(request, {h}, &out)) {
      return out;
    }
  }

  if (!scan_context_.config().enabled || scan_context_.empty()) {
    return out;
  }

  const Cloud::Ptr leveled_query = transformCloud(*request.source_local, T_level_body);
  if (!leveled_query || leveled_query->empty()) {
    return out;
  }

  const YawSweepSchedule schedule =
    makeYawSweepSchedule(config_.yaw_sweep_count, /*has_trusted_seed=*/true);

  std::optional<Eigen::Vector3d> search_center;
  double local_radius = 0.0;
  std::vector<double> region_bounds;
  if (request.status == LocalizationStatus::Initializing) {
    region_bounds = config_.cold_start_region_bounds;
  } else if (request.last_trusted_map_body.has_value()) {
    search_center = request.last_trusted_map_body->block<3, 1>(0, 3);
    local_radius = (request.status == LocalizationStatus::Suspect) ? config_.suspect_search_radius
                                                                   : config_.lost_search_radius;
  }

  // 2. Primary Scan Context query (local radius if recovering with last trusted pose, or full/region on
  // cold start).
  std::vector<PlaceCandidate> primary_candidates =
    scan_context_.query(*leveled_query, search_center, local_radius, region_bounds, config_.max_candidates);

  if (!primary_candidates.empty()) {
    out.best_descriptor_distance = primary_candidates.front().descriptor_distance;
    const auto seed_batch =
      buildHypothesesFromCandidates(primary_candidates, T_level_body, schedule.primary_offsets, "sc_seed");
    if (evaluateBatch(request, seed_batch, &out)) {
      return out;
    }

    const auto sweep_batch = buildHypothesesFromCandidates(
      primary_candidates, T_level_body, schedule.fallback_offsets, "sc_sweep");
    if (evaluateBatch(request, sweep_batch, &out)) {
      return out;
    }
  }

  // 3. Global fallback when local radius search did not find a valid 6-DOF match.
  const bool was_local_restricted = search_center.has_value() && local_radius > 0.0;
  if (was_local_restricted && config_.global_fallback_candidates > 0) {
    std::set<int> tried_kfs;
    for (const auto & c : primary_candidates) {
      tried_kfs.insert(c.keyframe_index);
    }
    const int req_n = static_cast<int>(tried_kfs.size()) + config_.global_fallback_candidates;
    const auto all_global = scan_context_.query(*leveled_query, std::nullopt, 0.0, {}, req_n);
    std::vector<PlaceCandidate> fallback_candidates;
    fallback_candidates.reserve(static_cast<std::size_t>(config_.global_fallback_candidates));
    for (const auto & c : all_global) {
      if (tried_kfs.count(c.keyframe_index) > 0U) {
        continue;
      }
      fallback_candidates.push_back(c);
      if (static_cast<int>(fallback_candidates.size()) >= config_.global_fallback_candidates) {
        break;
      }
    }
    if (!fallback_candidates.empty()) {
      const auto fb_seed = buildHypothesesFromCandidates(
        fallback_candidates, T_level_body, schedule.primary_offsets, "sc_global_seed");
      if (evaluateBatch(request, fb_seed, &out)) {
        return out;
      }
      const auto fb_sweep = buildHypothesesFromCandidates(
        fallback_candidates, T_level_body, schedule.fallback_offsets, "sc_global_sweep");
      evaluateBatch(request, fb_sweep, &out);
    }
  }

  return out;
}

}  // namespace icp_relocalization::v2
