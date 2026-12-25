#include "traj_opt/minco_optimizer.hpp"
#include "minco_core/components/terrain_profile.hpp"
#include "minco_core/planning_deadline.hpp"
#include "traj_opt/dynamic_risk.hpp"

#include <algorithm>

#define POS_IDX 0
#define VEL_IDX 1
#define ACC_IDX 2
namespace minco_planner {
using Mat62d = Eigen::Matrix<double, 6, 2>;

double MincoOptimizer::optimize(const std::vector<Eigen::Vector3d> & waypoints,
  const Eigen::Matrix3d & start_state,
  const Eigen::Matrix3d & end_state,
  const VecDf & local_magnitudes,
  geometry_utils::Trajectory & out_traj,
  const DynamicRisk * risk,
  bool dynamics_retry,
  const CliffRisk * cliff_risk,
  const VecDf * node_limits)
{
  // 1. Setup the optimization problem
  last_iteration_count_ = 0;
  last_return_code_ = 0;
  last_objective_total_ = std::numeric_limits<double>::quiet_NaN();
  last_query_failure_count_ = 0;
  opt_vars_.query_failure_count = 0;
  opt_vars_.risk = risk;
  opt_vars_.cliff_risk = cliff_risk;
  opt_vars_.node_limits = node_limits;
  opt_vars_.penaltyWeights = cfg_.penaltyWeights;
  if (dynamics_retry) {
    opt_vars_.penaltyWeights.segment<2>(1) *= 4.;
  }

  if (!setupProblemAndCheck(waypoints, start_state, end_state)) {
    cout << YELLOW << " -- [TrajOpt] Error in setup problem, force return." << RESET << endl;
    last_return_code_ = lbfgs::LBFGSERR_INVALIDPARAMETERS;
    return INFINITY;
  }

  // 2. Pack variables x = [tau, xi]
  // tau: unconstrained time variables
  // xi: stacked intermediate control points
  // [Theory] We optimize an unconstrained vector and map tau -> positive segment times.
  VecDf x(opt_vars_.dim_t + opt_vars_.dim_p);
  Eigen::Map<VecDf> tau(x.data(), opt_vars_.dim_t);
  Eigen::Map<VecDf> xi(x.data() + opt_vars_.dim_t, opt_vars_.dim_p);
  opt_vars_.local_magnitudes = local_magnitudes;
  opt_vars_.penalty_log.resize(6);  // Energy, pos, vel, acc, attract, time_barrier
  opt_vars_.penalty_log.setZero();

  if (opt_vars_.times.minCoeff() < 1e-3) {
    cout << YELLOW << " -- [TrajOpt] Error, the init times have zero, force return." << RESET << endl;
    cout << " -- Head PVA: " << endl;
    cout << opt_vars_.headPVA << endl;
    cout << " -- Tail PVA: " << endl;
    cout << opt_vars_.tailPVA << endl;
    cout << " -- Times: " << endl;
    cout << opt_vars_.times.transpose() << endl;
    return INFINITY;
  }

  gcopter::backwardMapTToTau(opt_vars_.times, tau);
  xi = Eigen::Map<const VecDf>(opt_vars_.points.data(), opt_vars_.points.size());

  opt_vars_.iter_num = 0;
  double minCostFunctional = 0.0;

  // 3. Configure L-BFGS
  lbfgs::lbfgs_parameter_t lbfgs_params;
  lbfgs_params.mem_size = 16;
  lbfgs_params.past = 3;
  lbfgs_params.min_step = 1.0e-32;
  lbfgs_params.g_epsilon = 0.0;
  lbfgs_params.delta = cfg_.opt_accuracy;  // Gradient tolerance
  lbfgs_params.max_iterations = dynamics_retry ? 96 : 256;

  // 4. Run the optimizer
  // [Theory] L-BFGS is a limited-memory quasi-Newton method.
  int ret = lbfgs::lbfgs_optimize(x,
    minCostFunctional,
    &MincoOptimizer::costFunctional,
    &MincoOptimizer::stepBound,
    nullptr,
    &this->opt_vars_,
    lbfgs_params);
  last_iteration_count_ = opt_vars_.iter_num;
  last_return_code_ = ret;
  last_objective_total_ = minCostFunctional;
  last_query_failure_count_ = opt_vars_.query_failure_count;

  if (ret >= 0 || ret == lbfgs::LBFGSERR_MAXIMUMITERATION) {
    // 5. Decode the solution and build the output trajectory
    gcopter::forwardMapTauToT(tau, opt_vars_.times);
    if (cfg_.print_optimizer_log) {
      cout << " -- [MincoOpt] Opt finish, with iter num: " << opt_vars_.iter_num << "\n";
      cout << "\tEnergy: " << opt_vars_.penalty_log(0) << endl;
      cout << "\tPos: " << opt_vars_.penalty_log(1) << endl;
      cout << "\tVel: " << opt_vars_.penalty_log(2) << endl;
      cout << "\tAcc: " << opt_vars_.penalty_log(3) << endl;
      cout << "\tAttract: " << opt_vars_.penalty_log(4) << endl;
      cout << "\tTime Barrier: " << opt_vars_.penalty_log(5) << endl;
      cout << "\tOptimized Time: " << opt_vars_.times.sum() << endl;
    }

    opt_vars_.points = Eigen::Map<const Eigen::Matrix2Xd>(xi.data(), 2, opt_vars_.piece_num - 1);
    opt_vars_.minco_solver_->setParameters(opt_vars_.points, opt_vars_.times);
    opt_vars_.minco_solver_->getTrajectory(out_traj);

    opt_vars_.init_ts = opt_vars_.times;
    opt_vars_.init_ps.clear();
    opt_vars_.init_ps.reserve(static_cast<size_t>(opt_vars_.points.cols()));
    for (int i = 0; i < opt_vars_.points.cols(); ++i) {
      minco_planner::PlanningDeadline::check();
      opt_vars_.init_ps.emplace_back(opt_vars_.points(0, i), opt_vars_.points(1, i), 0.0);
    }
    opt_vars_.default_init = false;
  } else {
    // 5'. Optimization failed
    minCostFunctional = INFINITY;
  }
  return minCostFunctional;
}

double MincoOptimizer::stepBound(void * ptr, const VecDf &, const VecDf & d)
{
  const auto & opt_vars = *static_cast<const OptVars *>(ptr);
  constexpr double kMaxTauStep = 2.0;
  const double max_dtau = d.head(opt_vars.dim_t).cwiseAbs().maxCoeff();
  return max_dtau > 1e-6 ? kMaxTauStep / max_dtau : 1.0e20;
}

double MincoOptimizer::costFunctional(void * ptr, const VecDf & x, VecDf & g)
{
  PlanningDeadline::check();
  auto & opt_vars = *static_cast<OptVars *>(ptr);
  const auto & minco_solver = opt_vars.minco_solver_;
  const int dim_t = opt_vars.dim_t;
  const int dim_p = opt_vars.dim_p;
  auto & times = opt_vars.times;
  auto & partialGradByCoeffs = opt_vars.partialGradByCoeffs;
  auto & partialGradByTimes = opt_vars.partialGradByTimes;
  auto & gradByPoints = opt_vars.gradByPoints;
  auto & gradByTimes = opt_vars.gradByTimes;
  auto & penalty_log = opt_vars.penalty_log;

  ++opt_vars.iter_num;
  penalty_log(4) = 0.0;
  penalty_log(5) = 0.0;

  const Eigen::Map<const VecDf> tau(x.data(), dim_t);
  const Eigen::Map<const Eigen::Matrix2Xd> points(x.data() + dim_t, 2, opt_vars.piece_num - 1);
  Eigen::Map<VecDf> grad_tau(g.data(), dim_t);
  Eigen::Map<VecDf> grad_points(g.data() + dim_t, dim_p);

  gcopter::forwardMapTauToT(tau, times);
  minco_solver->setParameters(points, times);

  double cost = 0.0;
  minco_solver->getEnergy(cost);
  minco_solver->getEnergyPartialGradByCoeffs(partialGradByCoeffs);
  minco_solver->getEnergyPartialGradByTimes(partialGradByTimes);
  penalty_log(0) = cost;

  constraintsFunctional(opt_vars, minco_solver->getCoeffs(), cost);
  minco_solver->propogateGrad(partialGradByCoeffs, partialGradByTimes, gradByPoints, gradByTimes);

  // MINCO interpolates the control points at the internal segment boundaries.
  const double weightAtt = opt_vars.penaltyWeights[3];
  if (weightAtt > 0.0) {
    for (int i = 0; i < points.cols(); ++i) {
      const Eigen::Vector2d p_a = points.col(i) - opt_vars.waypoint_attractor.col(i + 1);
      const double violaAtt = p_a.squaredNorm() - 0.01;
      double violaAttPena, violaAttPenaD;
      if (gcopter::smoothedL1(violaAtt, opt_vars.smooth_eps, violaAttPena, violaAttPenaD)) {
        cost += weightAtt * violaAttPena;
        gradByPoints.col(i) += (2.0 * weightAtt * violaAttPenaD) * p_a;
        penalty_log(4) = std::max(penalty_log(4), violaAtt);
      }
    }
  }

  cost += opt_vars.rho * times.sum();
  gradByTimes.array() += opt_vars.rho;
  computeTimeBarrier(opt_vars, points, cost);

  gcopter::propagateGradientTToTau(tau, gradByTimes, grad_tau);
  if (dim_p > 0) {
    grad_points = Eigen::Map<const VecDf>(gradByPoints.data(), gradByPoints.size());
  }
  return cost;
}

void MincoOptimizer::computeTimeBarrier(
  OptVars & opt_vars, const Eigen::Map<const Eigen::Matrix2Xd> & points, double & cost)
{
  const int N = opt_vars.piece_num;
  const double w_barrier = opt_vars.penaltyWeights(4);
  const double amax_safe = std::max(1e-3, opt_vars.magnitudeBounds[2]);
  const double v_curr = opt_vars.headPVA.col(1).norm();
  const double v_tail = opt_vars.tailPVA.col(1).norm();

  for (int i = 0; i < N; ++i) {
    PlanningDeadline::check();
    const double t_i = opt_vars.times(i);
    const double vmax_safe = std::max(1e-3, opt_vars.local_magnitudes(i));
    Eigen::Vector2d p_start = opt_vars.headPVA.col(0);
    Eigen::Vector2d p_end = opt_vars.tailPVA.col(0);
    if (i > 0) {
      p_start = points.col(i - 1);
    }
    if (i < N - 1) {
      p_end = points.col(i);
    }

    const Eigen::Vector2d d_vec = p_end - p_start;
    const double dist = d_vec.norm();
    double t_min = dist / vmax_safe;
    double dt_d_dist = 1.0 / vmax_safe;

    if (i == N - 1 && v_tail < 0.1) {
      const double d_crit = vmax_safe * vmax_safe / (2.0 * amax_safe);
      if (dist <= d_crit) {
        t_min = std::sqrt(2.0 * dist / amax_safe);
        dt_d_dist = dist > 1e-6 ? 1.0 / std::sqrt(2.0 * amax_safe * dist) : 0.0;
      } else {
        t_min += vmax_safe / (2.0 * amax_safe);
      }
      if (N == 1 && v_curr / amax_safe > t_min) {
        t_min = v_curr / amax_safe;
        dt_d_dist = 0.0;
      }
    }

    if (t_i < t_min) {
      const double violation = t_min - t_i;
      const double violation2 = violation * violation;
      const double grad = 3.0 * w_barrier * violation2;
      cost += w_barrier * violation2 * violation;
      opt_vars.gradByTimes(i) -= grad;
      if (dt_d_dist > 0.0 && dist > 1e-6) {
        const Eigen::Vector2d g_seg = (grad * dt_d_dist / dist) * d_vec;
        if (i < N - 1) {
          opt_vars.gradByPoints.col(i) += g_seg;
        }
        if (i > 0) {
          opt_vars.gradByPoints.col(i - 1) -= g_seg;
        }
      }
      opt_vars.penalty_log(5) = std::max(opt_vars.penalty_log(5), violation);
    }
  }
}

void MincoOptimizer::constraintsFunctional(
  OptVars & opt_vars, const Eigen::MatrixX2d & coeffs, double & cost)
{
  const auto & T = opt_vars.times;
  const auto & map = opt_vars.map;
  const auto * risk = opt_vars.risk;
  const int integral_res = opt_vars.integral_res;
  const double smooth_eps = opt_vars.smooth_eps;
  const double safe_dist = opt_vars.magnitudeBounds[0];
  const double amax = opt_vars.magnitudeBounds[2];
  const double amaxSqr = amax * amax;
  const double weightPos = opt_vars.penaltyWeights[0];
  const double weightVel = opt_vars.penaltyWeights[1];
  const double weightAcc = opt_vars.penaltyWeights[2];
  auto & partialGradByTimes = opt_vars.partialGradByTimes;
  auto & partialGradByCoeffs = opt_vars.partialGradByCoeffs;
  auto & startGrad = opt_vars.startGrad;

  const int piece_num = opt_vars.piece_num;
  const double integralFrac = 1.0 / integral_res;
  Vec3f max_pena = Vec3f::Zero();
  rog_map::QueryResult query;
  DynamicRisk::Sample sample;
  const auto * cliff = opt_vars.cliff_risk;
  double cliff_cost = 0.;
  Eigen::Vector2d cliff_grad = Eigen::Vector2d::Zero();
  if (risk) {
    startGrad.setZero();
  }
  double startTime = 0.;
  for (int i = 0; i < piece_num; i++) {
    PlanningDeadline::check();
    const Mat62d & c = coeffs.block<6, 2>(i * 6, 0);
    const double step = T(i) * integralFrac;
    const double local_vmax = opt_vars.local_magnitudes(i);
    const double local_vmaxSqr = local_vmax * local_vmax;
    for (int j = 0; j <= integral_res; j++) {
      PlanningDeadline::check();
      // The previous piece's last sample shares this piece's start position and time.
      const bool reuse_sample = i > 0 && j == 0;
      const bool at_end = j == integral_res;
      const double s1 = at_end ? T(i) : j * step;
      double s2 = s1 * s1;
      double s3 = s2 * s1;
      double s4 = s2 * s2;
      double s5 = s4 * s1;
      Vec6f beta0, beta1, beta2, beta3;
      beta0 << 1.0, s1, s2, s3, s4, s5;
      beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
      beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
      beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;

      const Eigen::Vector2d pos = c.transpose() * beta0;
      const Eigen::Vector2d vel = c.transpose() * beta1;
      const Eigen::Vector2d acc = c.transpose() * beta2;
      const Eigen::Vector2d jer = c.transpose() * beta3;

      double tmp_cost{0.0};
      Eigen::Vector2d gradPos = Eigen::Vector2d::Zero();
      Eigen::Vector2d gradVel = Eigen::Vector2d::Zero();
      Eigen::Vector2d gradAcc = Eigen::Vector2d::Zero();

      // For position cost
      if (weightPos > 0.0 && map) {
        if (!reuse_sample) {
          query = map->query(Eigen::Vector3d(pos.x(), pos.y(), 0.0));
          if (!query.ok) {
            ++opt_vars.query_failure_count;
          }
        }

        const double esdf_dist = query.ok ? query.distance : -safe_dist;
        const double violaPos = safe_dist - esdf_dist;
        double violaPosPena, violaPosPenaD;
        if (gcopter::smoothedL1(violaPos, smooth_eps, violaPosPena, violaPosPenaD)) {
          if (query.ok) {
            gradPos -= (weightPos * violaPosPenaD) * query.gradient.head<2>();
          }
          tmp_cost += weightPos * violaPosPena;
          if (violaPos > max_pena(POS_IDX))
            max_pena(POS_IDX) = violaPos;
        }
      }

      if (cliff) {
        if (!reuse_sample) {
          cliff_cost = 0.;
          cliff_grad.setZero();
          double nearest = cliff->safe_dist * cliff->safe_dist;
          Eigen::Vector2d radial = Eigen::Vector2d::Zero();
          for (const auto & point : cliff->points) {
            const Eigen::Vector2d delta = pos - point;
            if (delta.squaredNorm() < nearest) {
              nearest = delta.squaredNorm();
              radial = delta;
            }
          }
          const double d = std::sqrt(nearest);
          double penalty, derivative;
          if (gcopter::smoothedL1(cliff->safe_dist - d, smooth_eps, penalty, derivative)) {
            cliff_cost = cliff->weight * penalty;
            cliff_grad = -(cliff->weight * derivative / std::max(d, 1.e-9)) * radial;
          }
        }
        tmp_cost += cliff_cost;
        gradPos += cliff_grad;
      }

      // Penalize each shared velocity once, independently of quadrature step size.
      if (at_end && i + 1 < piece_num && opt_vars.node_limits) {
        const double cap = (*opt_vars.node_limits)[i + 1];
        const double violation = vel.squaredNorm() - cap * cap;
        double penalty, derivative;
        if (gcopter::smoothedL1(violation, smooth_eps, penalty, derivative)) {
          const Eigen::Vector2d grad = (2. * weightVel * derivative) * vel;
          cost += weightVel * penalty;
          partialGradByCoeffs.block<6, 2>(i * 6, 0) += beta1 * grad.transpose();
          partialGradByTimes(i) += grad.dot(acc);
          max_pena(VEL_IDX) = std::max(max_pena(VEL_IDX), violation);
        }
      }

      // For velocity cost
      const auto & violaVel = vel.squaredNorm() - local_vmaxSqr;
      double violaVelPena, violaVelPenaD;
      if (weightVel > 0 && gcopter::smoothedL1(violaVel, smooth_eps, violaVelPena, violaVelPenaD)) {
        gradVel += weightVel * violaVelPenaD * 2.0 * vel;
        tmp_cost += weightVel * violaVelPena;
        if (violaVel > max_pena(VEL_IDX))
          max_pena(VEL_IDX) = violaVel;
      }

      // For acceleration cost
      const auto & violaAcc = acc.squaredNorm() - amaxSqr;
      double violaAccPena, violaAccPenaD;
      if (weightAcc > 0 && gcopter::smoothedL1(violaAcc, smooth_eps, violaAccPena, violaAccPenaD)) {
        gradAcc += weightAcc * violaAccPenaD * 2.0 * acc;
        tmp_cost += weightAcc * violaAccPena;
        if (violaAcc > max_pena(ACC_IDX))
          max_pena(ACC_IDX) = violaAcc;
      }

      const double node = (j == 0 || at_end) ? 0.5 : 1.0;
      const double alpha = at_end ? 1.0 : j * integralFrac;
      if (risk) {
        if (!reuse_sample) {
          sample = risk->evaluate(Eigen::Vector3d(pos.x(), pos.y(), 0.0), startTime + s1);
        }
        tmp_cost += sample.cost;
        gradPos += sample.gradient.head<2>();
        const double shift = node * step * sample.timeDerivative;
        startGrad(i) += shift;
        partialGradByTimes(i) += alpha * shift;
      }
      partialGradByCoeffs.block<6, 2>(i * 6, 0) +=
        (beta0 * gradPos.transpose() + beta1 * gradVel.transpose() + beta2 * gradAcc.transpose()) * node *
        step;
      partialGradByTimes(i) +=
        (gradPos.dot(vel) + gradVel.dot(acc) + gradAcc.dot(jer)) * alpha * node * step +
        node * integralFrac * tmp_cost;
      cost += node * step * tmp_cost;
    }
    startTime += T(i);
  }
  // Increasing T_i shifts the absolute time of every node in every later
  // piece, in addition to scaling the local integration interval above.
  if (risk) {
    double suffix = 0.;
    for (int i = piece_num - 1; i >= 0; --i) {
      partialGradByTimes(i) += suffix;
      suffix += startGrad(i);
    }
  }

  opt_vars.penalty_log.segment<3>(1) = max_pena;
}

bool MincoOptimizer::setupProblemAndCheck(const std::vector<Eigen::Vector3d> & waypoints,
  const Eigen::Matrix3d & start_state,
  const Eigen::Matrix3d & end_state)
{
  // 1. Decide the number of polynomial pieces
  int N = waypoints.size() - 1;
  if (N <= 0) {
    return false;
  }

  // 2. Allocate optimization context
  opt_vars_.piece_num = N;
  opt_vars_.headPVA = start_state.topRows<2>();
  opt_vars_.tailPVA = end_state.topRows<2>();
  opt_vars_.times.resize(N);
  opt_vars_.points.resize(2, N - 1);
  opt_vars_.waypoint_attractor.resize(2, N + 1);
  for (int i = 0; i < N - 1; ++i) {
    minco_planner::PlanningDeadline::check();
    opt_vars_.waypoint_attractor.col(i + 1) = waypoints[i + 1].head<2>();
  }
  opt_vars_.waypoint_attractor.col(0) = opt_vars_.headPVA.col(0);
  opt_vars_.waypoint_attractor.rightCols(1) = opt_vars_.tailPVA.col(0);

  // 3. Set variable dimensions
  opt_vars_.dim_t = N;
  opt_vars_.dim_p = 2 * (N - 1);

  // 4. Allocate gradient buffers
  opt_vars_.gradByPoints.resize(2, N - 1);
  opt_vars_.gradByTimes.resize(N);
  opt_vars_.partialGradByCoeffs.resize(6 * N, 2);
  opt_vars_.partialGradByTimes.resize(N);
  opt_vars_.startGrad.resize(N);

  // 5. Initialize time and point guesses
  DefaultInit();

  // Apply warm-start (shifted hot start) if provided and sizes match.
  if (!opt_vars_.default_init) {
    const bool ts_ok = (opt_vars_.init_ts.size() == opt_vars_.times.size());
    const bool ps_ok = (opt_vars_.init_ps.size() == static_cast<size_t>(opt_vars_.points.cols()));
    if (ts_ok && ps_ok) {
      opt_vars_.times = opt_vars_.init_ts;
      for (int i = 0; i < opt_vars_.points.cols(); ++i) {
        minco_planner::PlanningDeadline::check();
        opt_vars_.points.col(i) = opt_vars_.init_ps[static_cast<size_t>(i)].head<2>();
      }
    } else {
      // Size mismatch: fallback to cold init.
      opt_vars_.default_init = true;
    }
  }

  // 6. Set boundary conditions for MINCO
  opt_vars_.minco_solver_->setConditions(opt_vars_.headPVA, opt_vars_.tailPVA, N);
  return true;
}

void MincoOptimizer::DefaultInit()
{
  // 1. Extract segment distance computation logic.
  const auto computeDis = [this]() -> VecDf {
    return (opt_vars_.waypoint_attractor.leftCols(opt_vars_.piece_num) -
            opt_vars_.waypoint_attractor.rightCols(opt_vars_.piece_num))
      .colwise()
      .norm()
      .transpose();
  };
  const VecDf dis = computeDis();

  // 2. Allocate initial times with kinematic-aware startup / stopping compensation.
  const double max_vel = cfg_.max_vel;
  const double max_acc = cfg_.max_acc;
  const double cruise_speed = std::max(1e-3, max_vel);
  const double v_tail = opt_vars_.tailPVA.col(1).norm();
  const bool is_stopping = (v_tail < 0.1);

  opt_vars_.times.resize(opt_vars_.piece_num);
  for (int i = 0; i < opt_vars_.piece_num; ++i) {
    minco_planner::PlanningDeadline::check();
    const double d = std::max(0.0, dis(i));
    double t = 0.1;
    if (i == 0) {
      // First segment: conservative startup time to avoid speed spike.
      const double t_acc = std::sqrt(std::max(0.0, 2.0 * d / max_acc));
      const double t_cons = d / std::max(1e-3, max_vel * 0.5);
      t = std::max(t_acc, t_cons);
    } else if (i == opt_vars_.piece_num - 1 && is_stopping) {
      // Last segment: add braking compensation for stop behavior.
      const double t_cruise = d / cruise_speed;
      const double t_brake = std::sqrt(std::max(0.0, 2.0 * d / max_acc));
      t = std::max(t_cruise, t_brake);
    } else {
      // Middle segments: keep original uniform-speed allocation.
      t = d / cruise_speed;
    }

    opt_vars_.times(i) = t;
  }
  opt_vars_.times = opt_vars_.times.cwiseMax(0.1);

  // 3. Initialize intermediate points from guide waypoints (unchanged).
  opt_vars_.points = opt_vars_.waypoint_attractor.block(0, 1, 2, opt_vars_.piece_num - 1);
}

void MincoOptimizer::setInitPsAndTs(const vec_Vec3f & init_ps, const VecDf & init_ts)
{
  // Store warm-start guesses. They will be applied after problem dimensions
  // are known (inside setupProblemAndCheck()).
  if (init_ts.size() == 0) {
    opt_vars_.default_init = true;
    opt_vars_.init_ps.clear();
    opt_vars_.init_ts.resize(0);
    return;
  }

  opt_vars_.default_init = false;
  opt_vars_.init_ps = init_ps;
  opt_vars_.init_ts = init_ts;
}
}  // namespace minco_planner
