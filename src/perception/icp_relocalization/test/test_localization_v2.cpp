#include "icp_relocalization/frame_history.hpp"
#include "icp_relocalization/global_relocalizer.hpp"
#include "icp_relocalization/localization_state_machine.hpp"
#include "icp_relocalization/point_to_plane_registration.hpp"
#include "icp_relocalization/pose_filter.hpp"
#include "icp_relocalization/scan_context.hpp"
#include "icp_relocalization/se3_math.hpp"

#include <cmath>
#include <filesystem>
#include <gtest/gtest.h>

namespace {

using namespace icp_relocalization::v2;

void addPlanePatch(Cloud & cloud,
  const Eigen::Vector3d & origin,
  const Eigen::Vector3d & axis_u,
  const Eigen::Vector3d & axis_v,
  const double len_u,
  const double len_v,
  const double step)
{
  const int nu = std::max(1, static_cast<int>(std::floor(len_u / step)));
  const int nv = std::max(1, static_cast<int>(std::floor(len_v / step)));
  for (int iu = 0; iu <= nu; ++iu) {
    const double u = (len_u * iu) / nu;
    for (int iv = 0; iv <= nv; ++iv) {
      const double v = (len_v * iv) / nv;
      const Eigen::Vector3d p = origin + u * axis_u + v * axis_v;
      cloud.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
    }
  }
}

// Build a strongly asymmetric structured 16m x 10m arena with floor, outer walls, and asymmetric interior
// obstacles.
Cloud::Ptr buildAsymmetricArena(const double step = 0.08)
{
  Cloud::Ptr map(new Cloud());
  const double Lx = 16.0;
  const double Ly = 10.0;
  const double H = 2.4;

  // Floor
  addPlanePatch(*map, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, Lx, Ly, step * 1.5);
  // Outer walls
  addPlanePatch(*map, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, Lx, H, step);
  addPlanePatch(*map, {0.0, Ly, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, Lx, H, step);
  addPlanePatch(*map, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, Ly, H, step);
  addPlanePatch(*map, {Lx, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, Ly, H, step);

  // Asymmetric interior partitions / pillars
  addPlanePatch(*map, {4.5, 1.5, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, 4.5, 2.0, step);
  addPlanePatch(*map, {4.5, 6.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 3.5, 2.0, step);
  addPlanePatch(*map, {10.5, 3.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, 5.5, 2.2, step);
  addPlanePatch(*map, {12.5, 1.5, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 2.0, 1.8, step);
  addPlanePatch(*map, {8.0, 1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 1.8, 1.5, step);
  return map;
}

// Build a degenerate straight corridor along X with NO endcaps (X translation is unobservable).
Cloud::Ptr buildDegenerateCorridor(const double step = 0.08)
{
  Cloud::Ptr map(new Cloud());
  // Floor
  addPlanePatch(*map, {-15.0, -2.5, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 30.0, 5.0, step * 1.5);
  // Left & right walls parallel to X axis
  addPlanePatch(*map, {-15.0, -2.5, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 30.0, 2.5, step);
  addPlanePatch(*map, {-15.0, 2.5, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 30.0, 2.5, step);
  return map;
}

}  // namespace

TEST(Se3Math, ExpLogRoundtripAndLevelFromTiltedImu)
{
  Vector6d xi;
  xi << 1.25, -0.75, 0.35, 0.18, -0.24, 1.15;
  const Eigen::Matrix4d T = se3Exp(xi);
  const Vector6d xi_rec = se3Log(T);
  EXPECT_LT((xi - xi_rec).norm(), 1.0e-10);
  EXPECT_LT((T * poseInverse(T) - Eigen::Matrix4d::Identity()).norm(), 1.0e-12);

  // Real-robot tilted IMU mount (roll=0.526, pitch=0.394, yaw=1.005).
  const Eigen::Matrix4d T_odom_body = poseFromXyzRpy({2.5, -1.3, 0.4, 0.526, 0.394, 1.005});
  const Eigen::Matrix4d T_level_body = levelFromBodyTransform(T_odom_body);
  // In odom frame, T_odom_level = T_odom_body * inv(T_level_body) must have pure gravity-aligned Z axis!
  const Eigen::Matrix4d T_odom_level = T_odom_body * poseInverse(T_level_body);
  const Eigen::Vector3d z_axis = T_odom_level.block<3, 3>(0, 0).col(2);
  EXPECT_NEAR(z_axis.x(), 0.0, 1.0e-10);
  EXPECT_NEAR(z_axis.y(), 0.0, 1.0e-10);
  EXPECT_NEAR(z_axis.z(), 1.0, 1.0e-10);
  EXPECT_NEAR(yawFromMatrix(T_odom_level), yawFromMatrix(T_odom_body), 1.0e-10);
}

TEST(PointToPlaneRegistration, NoisyTrackingCannotClearDegradation)
{
  RegistrationResult observation;
  observation.converged = observation.measurement_information.valid = true;
  observation.measurement_information.rank = 6;
  observation.model_validity_rmse_limit = .20;
  observation.quality.rmse = .093027;
  observation.quality.residual_ok = false;
  EXPECT_TRUE(observation.modelValid());
  EXPECT_FALSE(observation.canRestoreTracking());
  observation.quality.rmse = .06;
  observation.quality.residual_ok = true;
  observation.measurement_information.rank = 4;
  EXPECT_TRUE(observation.canRestoreTracking());
  EXPECT_FALSE(observation.anchorValid());
  observation.converged = false;
  EXPECT_FALSE(observation.canRestoreTracking());
}

TEST(PointToPlaneRegistration, PlaneWeightOnlyChangesFineTracking)
{
  const auto arena = buildAsymmetricArena();
  RegistrationConfig config;
  PointToPlaneRegistration reg;
  ASSERT_TRUE(reg.setTargetMap(*arena, config));
  const auto pose = yawGuess(0.65, {2.8, 3.8, 0.4});
  const auto scan = ScanContextIndex::simulateScan(*arena, pose, MapIndexConfig{});
  const auto anchor = reg.align(*scan, pose, 1.0, true);
  const auto tracking = reg.align(*scan, pose, 1.0, false, PointToPlaneRegistration::Mode::Tracking);
  ASSERT_TRUE(anchor.converged);
  ASSERT_TRUE(tracking.converged);
  config.tracking_plane_full_weight_ratio = 0.0;
  ASSERT_TRUE(reg.setTargetMap(*arena, config));
  const auto reference = reg.align(*scan, pose, 1.0, true);
  const auto plain = reg.align(*scan, pose, 1.0, false, PointToPlaneRegistration::Mode::Tracking);
  EXPECT_TRUE(anchor.T_map_source.isApprox(reference.T_map_source));
  EXPECT_TRUE(anchor.hessian_analysis.hessian.isApprox(reference.hessian_analysis.hessian));
  EXPECT_LT(tracking.hessian_analysis.hessian.trace(), plain.hessian_analysis.hessian.trace());
}

TEST(PointToPlaneRegistration, ConvergesFromCoarseOffsetAndDetectsCorridorDegeneracy)
{
  const Cloud::Ptr arena = buildAsymmetricArena(0.08);
  RegistrationConfig reg_cfg;
  reg_cfg.target_voxel_resolution = 0.10;
  reg_cfg.coarse_voxel_resolution = 0.25;
  reg_cfg.source_voxel_resolution = 0.15;
  reg_cfg.min_correspondences = 40;
  reg_cfg.min_correspondence_ratio = 0.30;
  reg_cfg.min_overlap_ratio = 0.45;
  reg_cfg.max_rmse = 0.15;

  PointToPlaneRegistration reg;
  ASSERT_TRUE(reg.setTargetMap(*arena, reg_cfg));
  ASSERT_TRUE(reg.ready());

  // Simulate scan at true pose (2.8, 3.8, 0.4, yaw=0.65).
  MapIndexConfig scan_cfg;
  scan_cfg.max_range = 15.0;
  scan_cfg.scan_voxel = 0.15;
  const Eigen::Matrix4d T_true = yawGuess(0.65, {2.8, 3.8, 0.4});
  const Cloud::Ptr scan = ScanContextIndex::simulateScan(*arena, T_true, scan_cfg);
  ASSERT_GT(scan->size(), 200U);

  // Coarse offset: ~0.68m translation and 20 deg yaw.
  const Eigen::Matrix4d T_guess = yawGuess(0.65 + degreesToRadians(20.0), {3.3, 3.35, 0.52});
  const RegistrationResult res = reg.align(*scan, T_guess, 1.0, true);
  EXPECT_TRUE(res.converged);
  EXPECT_TRUE(res.anchorValid());
  EXPECT_TRUE(res.modelValid());
  EXPECT_EQ(res.quality.observable_rank, 6);
  const PoseDelta err = computePoseDelta(T_true, res.T_map_source, false);
  EXPECT_LT(err.translation, 0.03);
  EXPECT_LT(radiansToDegrees(err.rotation_rad), 1.0);

  // Now verify corridor degeneracy detection.
  const Cloud::Ptr corridor = buildDegenerateCorridor(0.08);
  PointToPlaneRegistration corr_reg;
  ASSERT_TRUE(corr_reg.setTargetMap(*corridor, reg_cfg));
  const Eigen::Matrix4d T_corr = yawGuess(0.0, {0.0, 0.2, 0.4});
  const Cloud::Ptr corr_scan = ScanContextIndex::simulateScan(*corridor, T_corr, scan_cfg);
  ASSERT_GT(corr_scan->size(), 150U);
  const Eigen::Matrix4d T_corr_guess = yawGuess(degreesToRadians(3.0), {0.3, 0.0, 0.45});
  const RegistrationResult corr_res = corr_reg.align(*corr_scan, T_corr_guess);
  EXPECT_TRUE(corr_res.converged) << "iters=" << corr_res.iterations
                                  << " rank=" << corr_res.quality.observable_rank
                                  << " rmse=" << corr_res.quality.rmse
                                  << " corr=" << corr_res.quality.correspondences
                                  << " t_spec=" << corr_res.quality.translation_spectrum.transpose()
                                  << " r_spec=" << corr_res.quality.rotation_spectrum.transpose()
                                  << " weak=" << corr_res.quality.weak_directions[0]
                                  << corr_res.quality.weak_directions[1]
                                  << corr_res.quality.weak_directions[2]
                                  << corr_res.quality.weak_directions[3]
                                  << corr_res.quality.weak_directions[4]
                                  << corr_res.quality.weak_directions[5]
                                  << " lin_res=" << corr_res.linear_solve.relative_residual
                                  << " fallback=" << corr_res.linear_solve.used_rank_fallback;
  EXPECT_LT(corr_res.quality.observable_rank, 6);
  EXPECT_TRUE(corr_res.quality.weak_directions[0]);  // X translation is weak
  EXPECT_FALSE(corr_res.anchorValid());
  EXPECT_TRUE(corr_res.modelValid());
}

TEST(PoseChainFilter, NormalUpdatePartialRankUpdateAndDriftNisRejection)
{
  OdometryNoiseConfig noise;
  PoseChainFilter filter(noise);

  const Eigen::Matrix4d T_true0 = yawGuess(0.2, {2.0, 3.0, 0.35});
  const Eigen::Matrix4d T_odom0 = Eigen::Matrix4d::Identity();
  filter.anchor(T_true0, T_odom0, Matrix6d::Identity() * 1.0e-4, 1.0, 0);
  ASSERT_TRUE(filter.anchored());

  // Small consistent motion with slight odometry drift.
  const Eigen::Matrix4d T_odom1 = yawGuess(0.05, {0.50, 0.02, 0.0});
  const FilterPrediction pred = filter.predict(T_odom1, 1.5);
  const Eigen::Matrix4d T_meas_small_err =
    pred.T_map_body * se3Exp((Vector6d() << 0.02, -0.01, 0.0, 0.0, 0.0, 0.005).finished());

  PoseSqrtInformation L_full = Matrix6d::Identity() * 50.0;  // 2 cm / 0.02 rad std
  const InnovationAssessment ok_nis =
    PoseChainFilter::assessInnovation(pred.T_map_body, pred.covariance_local, T_meas_small_err, L_full);
  EXPECT_TRUE(ok_nis.valid);
  EXPECT_EQ(ok_nis.degrees_of_freedom, 6);
  EXPECT_GT(ok_nis.upper_tail_probability, 0.01);

  const FilterUpdateResult upd = filter.update(pred, T_meas_small_err, L_full, T_odom1, 1.5);
  EXPECT_TRUE(upd.updated);
  EXPECT_LT(computePoseDelta(T_meas_small_err, upd.T_map_body, false).translation, 0.02);

  // Inject 1.09 m / 55.4 deg drift into odometry and check NIS innovation gate rejects it.
  const Eigen::Matrix4d T_drift = yawGuess(degreesToRadians(55.4), {0.77, 0.77, 0.0});
  const Eigen::Matrix4d T_odom_drifted = T_odom1 * T_drift;
  const FilterPrediction pred_drifted = filter.predict(T_odom_drifted, 1.75);
  const InnovationAssessment drift_nis = PoseChainFilter::assessInnovation(
    pred_drifted.T_map_body, pred_drifted.covariance_local, upd.T_map_body, L_full);
  EXPECT_TRUE(drift_nis.valid);
  EXPECT_LT(drift_nis.upper_tail_probability, 1.0e-6);
  EXPECT_GT(drift_nis.nis, 500.0);
}

TEST(LocalizationStateMachine, LifecycleFreezeAndResetCoordinator)
{
  LocalizationStateMachine sm;
  EXPECT_EQ(sm.status(), LocalizationStatus::Initializing);
  EXPECT_FALSE(LocalizationStateMachine::poseTrusted(sm.status()));

  // Cold start -> NORMAL
  sm.onTrustedCorrection("init ok", TrustedCorrectionSource::Relocalization);
  EXPECT_EQ(sm.status(), LocalizationStatus::Normal);
  EXPECT_TRUE(LocalizationStateMachine::poseTrusted(sm.status()));

  // TrustedPoseProjector keeps T_map_body strictly frozen during SUSPECT/LOST despite wild odom drift.
  TrustedPoseProjector projector;
  const Eigen::Matrix4d T_trusted = yawGuess(0.5, {4.6, 7.3, 0.35});
  projector.commitCorrection(T_trusted, 10.0, 0);
  const Eigen::Matrix4d T_wild_odom = yawGuess(1.8, {9.2, -4.1, 1.2});
  const auto frozen = projector.project(false, Eigen::Matrix4d::Identity(), T_wild_odom);
  EXPECT_TRUE(frozen.global_pose_available);
  EXPECT_TRUE(frozen.frozen_from_cache);
  EXPECT_LT((frozen.T_map_odom * T_wild_odom - T_trusted).norm(), 1.0e-11);

  // Repeated NIS conflicts escalate NORMAL -> OBS_DEGRADED -> SUSPECT -> LOST.
  sm.onCorrectionConflict("nis1", 2);
  EXPECT_EQ(sm.status(), LocalizationStatus::ObsDegraded);
  EXPECT_TRUE(LocalizationStateMachine::poseTrusted(sm.status()));
  sm.onCorrectionConflict("nis2", 2);
  EXPECT_EQ(sm.status(), LocalizationStatus::Suspect);
  EXPECT_TRUE(LocalizationStateMachine::tfFrozen(sm.status()));
  sm.onRecoveryFailure(2, "suspect_reloc");
  EXPECT_EQ(sm.status(), LocalizationStatus::Suspect);
  sm.onRecoveryFailure(2, "suspect_reloc");
  EXPECT_EQ(sm.status(), LocalizationStatus::Lost);

  // Reset coordinator enforces min_gap and idempotent retries.
  BackendResetCoordinator coord;
  const auto tx1 = coord.begin(100.0, 2.5, 0);
  ASSERT_TRUE(tx1.has_value());
  EXPECT_EQ(tx1->target_epoch, 1U);
  ASSERT_TRUE(coord.tryMarkSent(100.0));
  EXPECT_FALSE(coord.retryIfExpired(101.0, 3.0).has_value());
  const auto retry1 = coord.retryIfExpired(103.5, 3.0);
  ASSERT_TRUE(retry1.has_value());
  EXPECT_EQ(retry1->transaction_id, tx1->transaction_id);
  EXPECT_TRUE(coord.completeTransaction(tx1->transaction_id, true));
  EXPECT_EQ(coord.completedResets(), 1U);
  EXPECT_FALSE(coord.canBegin(101.0, 2.5));
  EXPECT_TRUE(coord.canBegin(103.0, 2.5));
}

TEST(BackendResetCoordinator, AutomaticResetStaysPendingThroughCooldownAndBrake)
{
  BackendResetCoordinator coord;
  const auto first = coord.begin(100., 2.5, 2);
  ASSERT_TRUE(first);
  ASSERT_TRUE(coord.tryMarkSent(100.5));
  ASSERT_TRUE(coord.completeTransaction(first->transaction_id, true));
  EXPECT_FALSE(coord.begin(101., 2.5, 3));  // Manual service still reports cooldown.
  const auto queued = coord.begin(101., 2.5, 3, true);
  ASSERT_TRUE(queued);
  EXPECT_EQ(queued->target_epoch, 4U);
  EXPECT_TRUE(coord.pending());
  EXPECT_FALSE(coord.begin(101.2, 2.5, 3, true));
  EXPECT_FALSE(coord.tryMarkSent(102.99));
  EXPECT_FALSE(coord.completeTransaction(queued->transaction_id, true));
  EXPECT_FALSE(coord.retryIfExpired(103.5, 0.5));
  ASSERT_TRUE(coord.tryMarkSent(103.5));
  EXPECT_FALSE(coord.tryMarkSent(103.6));
  EXPECT_FALSE(coord.retryIfExpired(103.9, 0.5));
  const auto retry = coord.retryIfExpired(104., 0.5);
  ASSERT_TRUE(retry);
  EXPECT_EQ(retry->transaction_id, queued->transaction_id);
  EXPECT_TRUE(coord.completeTransaction(queued->transaction_id, true));
  EXPECT_FALSE(coord.pending());
}

TEST(BackendResetCoordinator, FrontendEpochSupersedesUnsentRequestAndOldPose)
{
  BackendResetCoordinator coord;
  const auto queued = coord.begin(100., 2.5, 3, true);
  ASSERT_TRUE(queued);
  coord.cancelUnsent();
  EXPECT_FALSE(coord.pending());
  EXPECT_FALSE(coord.tryMarkSent(103.));
  EXPECT_FALSE(coord.retryIfExpired(110., 3.));

  LocalizationStateMachine sm;
  sm.onTrustedCorrection("initial fix", TrustedCorrectionSource::Relocalization);
  const auto previous = sm.generation();
  sm.onFrontendResetCompleted();
  EXPECT_GT(sm.generation(), previous);
  EXPECT_EQ(sm.status(), LocalizationStatus::Lost);
  sm.onTrustedCorrection("stale tracking", TrustedCorrectionSource::RegularObservation);
  EXPECT_FALSE(sm.poseTrusted(sm.status()));
  sm.onTrustedCorrection("new epoch", TrustedCorrectionSource::Relocalization);
  EXPECT_TRUE(sm.poseTrusted(sm.status()));
}

TEST(GlobalRelocalizer, InitialPoseFreeColdStartAndCacheRoundtrip)
{
  const Cloud::Ptr arena = buildAsymmetricArena(0.10);
  const std::string cache_dir =
    (std::filesystem::temp_directory_path() / "icp_reloc_v2_gtest_sc_cache").string();
  std::error_code ec;
  std::filesystem::remove_all(cache_dir, ec);

  ScanContextConfig sc_cfg;
  sc_cfg.num_rings = 24;
  sc_cfg.num_sectors = 72;
  sc_cfg.max_radius = 16.0;
  sc_cfg.downsample = 0.25;
  sc_cfg.lidar_height = 0.35;
  sc_cfg.augment_count = 3;
  sc_cfg.lateral_shift = 1.0;

  MapIndexConfig idx_cfg;
  idx_cfg.grid_step = 1.8;
  idx_cfg.sensor_height_above_ground = 0.35;
  idx_cfg.max_range = 16.0;
  idx_cfg.scan_voxel = 0.25;
  idx_cfg.min_scan_points = 80;
  idx_cfg.enable_disk_cache = true;
  idx_cfg.cache_dir = cache_dir;

  ScanContextIndex index;
  ASSERT_TRUE(index.buildFromGlobalCloud(*arena, "synthetic_arena_v1", sc_cfg, idx_cfg));
  ASSERT_GT(index.size(), 10U);

  // Verify binary disk cache roundtrip loads exact same keyframe count.
  ScanContextIndex index_cached;
  ASSERT_TRUE(index_cached.buildFromGlobalCloud(*arena, "synthetic_arena_v1", sc_cfg, idx_cfg));
  EXPECT_EQ(index_cached.size(), index.size());

  RegistrationConfig reg_cfg;
  reg_cfg.target_voxel_resolution = 0.12;
  reg_cfg.coarse_voxel_resolution = 0.25;
  reg_cfg.source_voxel_resolution = 0.15;
  reg_cfg.min_correspondences = 40;
  reg_cfg.min_correspondence_ratio = 0.30;
  reg_cfg.min_overlap_ratio = 0.45;
  reg_cfg.max_rmse = 0.15;
  PointToPlaneRegistration reg;
  ASSERT_TRUE(reg.setTargetMap(*arena, reg_cfg));

  RelocalizationConfig reloc_cfg;
  reloc_cfg.max_candidates = 12;
  reloc_cfg.yaw_sweep_count = 6;
  GlobalRelocalizer relocalizer(reg, index_cached, reloc_cfg);

  // Simulate scan at arbitrary unhinted pose (12.2, 6.4, 0.35, yaw=-2.15 rad).
  const Eigen::Matrix4d T_true = yawGuess(-2.15, {12.2, 6.4, 0.35});
  MapIndexConfig live_scan_cfg = idx_cfg;
  live_scan_cfg.scan_voxel = 0.15;
  const Cloud::Ptr live_scan = ScanContextIndex::simulateScan(*arena, T_true, live_scan_cfg);
  ASSERT_GT(live_scan->size(), 150U);

  RelocalizationRequest req;
  req.status = LocalizationStatus::Initializing;
  req.source_local = live_scan;
  req.T_odom_body = Eigen::Matrix4d::Identity();
  // NO startup hint, NO last trusted pose, NO region bounds!
  const RelocalizationOutcome out = relocalizer.run(req);
  EXPECT_TRUE(out.success);
  EXPECT_TRUE(out.best_registration.anchorValid());
  const PoseDelta err = computePoseDelta(T_true, out.T_map_body, false);
  EXPECT_LT(err.translation, 0.08);
  EXPECT_LT(radiansToDegrees(err.rotation_rad), 2.0);

  // A trusted seed can converge well outside a tight local recovery radius.
  // A global fallback must not commit the same distant fit while braking.
  req.status = LocalizationStatus::Lost;
  req.last_trusted_map_body = T_true;
  (*req.last_trusted_map_body)(0, 3) += .30;
  reloc_cfg.lost_search_radius = .10;
  relocalizer.configure(reloc_cfg);
  const auto distant = relocalizer.run(req);
  EXPECT_FALSE(distant.success);
  EXPECT_GT(distant.outside_radius, 0);
  reloc_cfg.lost_search_radius = 1.;
  relocalizer.configure(reloc_cfg);
  const auto near = relocalizer.run(req);
  ASSERT_TRUE(near.success);
  EXPECT_LT(computePoseDelta(T_true, near.T_map_body, false).translation, .08);
  // With no trusted pose (manual global relocalization), don't restrict the arena.
  req.last_trusted_map_body.reset();
  reloc_cfg.lost_search_radius = .10;
  relocalizer.configure(reloc_cfg);
  EXPECT_TRUE(relocalizer.run(req).success);

  // Tilted 37-deg partial-FOV cold start: rear sectors are unobserved (sky),
  // so Scan Context must not prefer sparse boundary keyframes over interior matches.
  const double tilt_pitch = degreesToRadians(37.0);
  const Eigen::Matrix4d T_tilt = poseFromXyzRpy({0.0, 0.0, 0.0, 0.0, tilt_pitch, 0.0});
  const Eigen::Matrix4d T_true_tilted = T_true * T_tilt;
  const Cloud::Ptr tilted_scan = ScanContextIndex::simulateScan(*arena, T_true_tilted, live_scan_cfg);
  ASSERT_GT(tilted_scan->size(), 100U);

  RelocalizationRequest tilted_req;
  tilted_req.status = LocalizationStatus::Initializing;
  tilted_req.source_local = tilted_scan;
  tilted_req.T_odom_body = T_tilt;
  const RelocalizationOutcome tilted_out = relocalizer.run(tilted_req);
  EXPECT_TRUE(tilted_out.success);
  EXPECT_TRUE(tilted_out.best_registration.anchorValid());
  const PoseDelta tilted_err = computePoseDelta(T_true_tilted, tilted_out.T_map_body, false);
  EXPECT_LT(tilted_err.translation, 0.08);
  EXPECT_LT(radiansToDegrees(tilted_err.rotation_rad), 2.0);

  std::filesystem::remove_all(cache_dir, ec);
}

TEST(LocalizationV2Test, StripCadUndersideSlabRemovesBasementAndPreservesNormalArena)
{
  const Cloud::Ptr arena = buildAsymmetricArena(0.15);
  const UndersideSlabStripResult normal_res = stripCadUndersideSlab(*arena);
  EXPECT_FALSE(normal_res.stripped);
  EXPECT_EQ(normal_res.stripped_points, 0U);
  EXPECT_EQ(normal_res.cloud->size(), arena->size());

  // Add a CAD underside basement slab at z = -0.20 m + thin outer perimeter skirt matching arena footprint.
  Cloud with_slab = *arena;
  std::size_t added_slab_pts = 0;
  for (double x = 0.0; x <= 16.0; x += 0.225) {
    for (double y = 0.0; y <= 10.0; y += 0.225) {
      with_slab.points.emplace_back(static_cast<float>(x), static_cast<float>(y), -0.20f);
      added_slab_pts += 1U;
    }
  }
  for (double z = -0.18; z <= -0.04; z += 0.02) {
    for (double x = 0.0; x <= 16.0; x += 1.0) {
      with_slab.points.emplace_back(static_cast<float>(x), 0.0f, static_cast<float>(z));
      with_slab.points.emplace_back(static_cast<float>(x), 10.0f, static_cast<float>(z));
      added_slab_pts += 2U;
    }
  }
  with_slab.width = static_cast<uint32_t>(with_slab.points.size());
  with_slab.height = 1U;

  const UndersideSlabStripResult stripped_res = stripCadUndersideSlab(with_slab);
  ASSERT_TRUE(stripped_res.stripped);
  EXPECT_GT(stripped_res.xy_overlap, 0.90);
  EXPECT_GT(stripped_res.cutoff_z, -0.15);
  EXPECT_LT(stripped_res.cutoff_z, -0.01);
  EXPECT_GE(stripped_res.stripped_points, added_slab_pts - 100U);
  for (const auto & p : stripped_res.cloud->points) {
    ASSERT_GE(p.z, static_cast<float>(stripped_res.cutoff_z) - 1.0e-5f);
  }
  // All real arena points (z >= 0.0) must be preserved.
  EXPECT_GE(stripped_res.cloud->size(), arena->size());
}
