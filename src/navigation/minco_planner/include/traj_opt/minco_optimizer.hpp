#ifndef MINCO_PLANNER__MINCO_OPTIMIZER_HPP_
#define MINCO_PLANNER__MINCO_OPTIMIZER_HPP_

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>

#include "data_structure/base/trajectory.h"
#include "traj_opt/minco.h"
#include "utils/header/color_text.hpp"
#include "utils/header/eigen_alias.hpp"
#include "utils/optimization/lbfgs.h"
#include "utils/optimization/optimization_utils.h"

#include "rog_map/map_query_interface.hpp"

namespace minco_planner {

using namespace super_utils;
using namespace traj_opt;
using namespace optimization_utils;
using namespace math_utils;
using namespace color_text;

struct DynamicRisk;
struct CliffRisk;

class MincoOptimizer
{
public:
  // === Internal Types ===
  // --- Optimizer Configuration ---
  struct Config
  {
    double safe_dist{0.3};
    double max_vel{5.0};
    double max_acc{5.0};
    double turn_angle_deadzone{0.174};
    double turn_angle_saturation{1.57};
    double min_turn_vel{1.0};
    double decay_power{2.0};

    double rho{0.01};
    double smooth_eps{0.01};

    VecDf magnitudeBounds, penaltyWeights;
    int time_allocation_iters{5};
    int integral_res{16};
    double opt_accuracy{1e-4};

    bool print_optimizer_log{true};
  } cfg_;

  // === Constructor & Lifecycle ===
  MincoOptimizer(const Config & cfg) : cfg_(cfg)
  {
    opt_vars_.minco_solver_ = std::make_shared<traj_opt::MINCO_S3NU2D>();
    opt_vars_.magnitudeBounds.resize(cfg_.magnitudeBounds.size());
    opt_vars_.penaltyWeights.resize(cfg_.penaltyWeights.size());
    opt_vars_.magnitudeBounds = cfg_.magnitudeBounds;
    opt_vars_.penaltyWeights = cfg_.penaltyWeights;
    opt_vars_.rho = cfg_.rho;
    opt_vars_.smooth_eps = cfg_.smooth_eps;
    opt_vars_.integral_res = cfg_.integral_res;
  }

  // === Core Planning Interfaces ===
  // --- Configuration and Initialization ---
  void setConfig(const Config & cfg)
  {
    cfg_ = cfg;
    opt_vars_.magnitudeBounds.resize(cfg_.magnitudeBounds.size());
    opt_vars_.penaltyWeights.resize(cfg_.penaltyWeights.size());
    opt_vars_.magnitudeBounds = cfg_.magnitudeBounds;
    opt_vars_.penaltyWeights = cfg_.penaltyWeights;
    opt_vars_.rho = cfg_.rho;
    opt_vars_.smooth_eps = cfg_.smooth_eps;
    opt_vars_.integral_res = cfg_.integral_res;
  }

  void setInitPsAndTs(const vec_Vec3f & init_ps, const VecDf & init_ts);

  void setMap(const std::shared_ptr<rog_map::MapQueryInterface> & map) { opt_vars_.map = map; }

  int lastIterationCount() const { return last_iteration_count_; }
  int lastReturnCode() const { return last_return_code_; }
  double lastObjectiveTotal() const { return last_objective_total_; }
  uint64_t lastQueryFailureCount() const { return last_query_failure_count_; }

  // --- Trajectory Optimization ---
  double optimize(const std::vector<Eigen::Vector3d> & waypoints,
    const Eigen::Matrix3d & start_state,
    const Eigen::Matrix3d & end_state,
    const VecDf & local_magnitudes,
    geometry_utils::Trajectory & out_traj,
    const DynamicRisk * risk = nullptr,
    bool dynamics_retry = false,
    const CliffRisk * cliff_risk = nullptr,
    const VecDf * node_limits = nullptr);

private:
  friend class MincoOptimizerTestPeer;
  // === Internal Types ===
  // --- Optimization Runtime Variables ---
  struct OptVars
  {
    int piece_num;
    int dim_t;
    int dim_p;
    int iter_num{0};
    double rho;
    double smooth_eps;
    int integral_res;
    bool default_init{true};

    // Borrowed only during this solve.
    const DynamicRisk * risk{nullptr};
    const CliffRisk * cliff_risk{nullptr};
    const VecDf * node_limits{nullptr};
    // Environment map pointer.
    std::shared_ptr<rog_map::MapQueryInterface> map;

    VecDf magnitudeBounds;
    VecDf penaltyWeights;
    VecDf local_magnitudes;

    Eigen::Matrix<double, 2, 3> headPVA;
    Eigen::Matrix<double, 2, 3> tailPVA;
    Eigen::Matrix2Xd waypoint_attractor;

    // Optimization cache for warm-start initialization from previous solution.
    VecDf init_ts;
    vec_Vec3f init_ps;

    // Optimization variables.
    VecDf times;
    Eigen::Matrix2Xd points;
    VecDf x;

    // Gradient cache.
    Eigen::Matrix2Xd gradByPoints;
    VecDf gradByTimes;
    Eigen::MatrixX2d partialGradByCoeffs;
    VecDf partialGradByTimes;
    VecDf startGrad;

    // Result cache.
    VecDf penalty_log;
    uint64_t query_failure_count{0};

    // MINCO solver instance.
    std::shared_ptr<traj_opt::MINCO_S3NU2D> minco_solver_;
  };

  // === Utility & Helper Functions ===
  // --- Problem Setup ---

  bool setupProblemAndCheck(const std::vector<Eigen::Vector3d> & waypoints,
    const Eigen::Matrix3d & start_state,
    const Eigen::Matrix3d & end_state);

  void DefaultInit();

  static double costFunctional(void * ptr, const VecDf & x, VecDf & g);
  static double stepBound(void * ptr, const VecDf & xp, const VecDf & d);

  // --- Constraint and Barrier Functions ---
  static void constraintsFunctional(OptVars & opt_vars, const Eigen::MatrixX2d & coeffs, double & cost);

  static void computeTimeBarrier(
    OptVars & opt_vars, const Eigen::Map<const Eigen::Matrix2Xd> & points, double & cost);

  // --- Time Reparameterization ---
  static void forwardT(const VecDf & tau, VecDf & T) { T = tau.array().exp(); }
  static void backwardT(const VecDf & T, VecDf & tau) { tau = T.array().log(); }

  // === State Variables & Caches ===
  OptVars opt_vars_;
  int last_iteration_count_{0};
  int last_return_code_{0};
  double last_objective_total_{std::numeric_limits<double>::quiet_NaN()};
  uint64_t last_query_failure_count_{0};
};

}  // namespace minco_planner

#endif
