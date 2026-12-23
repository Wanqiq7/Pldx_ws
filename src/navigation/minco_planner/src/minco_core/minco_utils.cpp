#include "minco_core/minco_utils.hpp"
#include "minco_core/planning_deadline.hpp"

#include "data_structure/base/trajectory.h"

namespace minco_planner::utils {

double quaternionToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  return std::isfinite(yaw) ? yaw : 0.0;
}

double calCurvatureDecay(
  double angle, double global_vmax, double deadzone, double saturation, double min_vel, double decay_power)
{
  if (angle < deadzone) {
    return global_vmax;
  }

  const double clamped_angle = std::min(angle, saturation);
  const double ratio = (clamped_angle - deadzone) / saturation;
  const double local_vmax = min_vel + (global_vmax - min_vel) * std::exp(-ratio * decay_power);

  return std::max(local_vmax, min_vel);
}

double getDistFromTrapezoid(
  double t, double total_length, double a_ref, double v_peak, double t_acc, double t_flat, double t_dec)
{
  const double t_total = t_acc + std::max(0.0, t_flat) + std::max(0.0, t_dec);
  if (t >= t_total) {
    return total_length;
  }

  const double d_acc = 0.5 * v_peak * v_peak / a_ref;
  const double d_flat = v_peak * std::max(0.0, t_flat);

  if (t <= t_acc) {
    const double v = a_ref * t;
    return clampValue(0.5 * v * v / a_ref, 0.0, total_length);
  }

  if (t <= t_acc + t_flat) {
    const double dt = t - t_acc;
    const double s = d_acc + v_peak * dt;
    return clampValue(s, 0.0, total_length);
  }

  const double dt = t - (t_acc + t_flat);
  const double v = std::max(0.0, v_peak - a_ref * dt);
  const double s = d_acc + d_flat + (v_peak + v) * 0.5 * dt;
  return clampValue(s, 0.0, total_length);
}

Eigen::Vector3d interpolateByArcLength(
  const std::vector<Eigen::Vector3d> & path, const std::vector<double> & accumulated_dist, double s)
{
  if (path.empty()) {
    return Eigen::Vector3d::Zero();
  }
  if (path.size() == 1 || accumulated_dist.size() != path.size()) {
    return path.front();
  }

  const double s_clamped = clampValue(s, 0.0, accumulated_dist.back());
  auto it = std::lower_bound(accumulated_dist.begin(), accumulated_dist.end(), s_clamped);
  if (it == accumulated_dist.begin()) {
    return path.front();
  }
  if (it == accumulated_dist.end()) {
    return path.back();
  }

  const size_t idx1 = static_cast<size_t>(std::distance(accumulated_dist.begin(), it));
  const size_t idx0 = idx1 - 1;
  const double s0 = accumulated_dist[idx0];
  const double s1 = accumulated_dist[idx1];
  const double denom = (s1 - s0);
  if (denom <= 1e-9) {
    return path[idx1];
  }
  const double ratio = clampValue((s_clamped - s0) / denom, 0.0, 1.0);
  return path[idx0] + ratio * (path[idx1] - path[idx0]);
}

ros_interfaces::msg::MpcPositionCommand sampleOptimizedTrajectory(const traj_opt::Trajectory & opt_traj,
  const traj_opt::Trajectory & yaw_traj,
  uint32_t traj_id,
  const std_msgs::msg::Header & header,
  int steps,
  double t_step)
{
  if (steps <= 0) {
    return {};
  }

  ros_interfaces::msg::MpcPositionCommand traj_msg;
  traj_msg.header = header;
  traj_msg.command_flag = ros_interfaces::msg::MpcPositionCommand::NORMAL_COMMAND;
  traj_msg.cmds.resize(steps);
  const double yaw_total_duration = yaw_traj.getTotalDuration();
  for (int i = 0; i < steps; ++i) {
    PlanningDeadline::check();
    double t = i * t_step;
    if (t > opt_traj.getTotalDuration()) {
      t = opt_traj.getTotalDuration();
    }
    const Eigen::Vector3d pos = opt_traj.getPos(t);
    const Eigen::Vector3d vel = opt_traj.getVel(t);
    const Eigen::Vector3d acc = opt_traj.getAcc(t);
    const Eigen::Vector3d jer = opt_traj.getJer(t);

    const double yaw_sample_time = clampValue(t, 0.0, std::max(0.0, yaw_total_duration));
    const double yaw = yaw_traj.getPos(yaw_sample_time)(0);
    const double yaw_dot = yaw_traj.getVel(yaw_sample_time)(0);

    auto & cmd = traj_msg.cmds[i];
    cmd.header = traj_msg.header;
    cmd.position.x = pos(0);
    cmd.position.y = pos(1);
    cmd.position.z = 0.0;
    cmd.velocity.x = vel(0);
    cmd.velocity.y = vel(1);
    cmd.velocity.z = vel(2);
    cmd.acceleration.x = acc(0);
    cmd.acceleration.y = acc(1);
    cmd.acceleration.z = acc(2);
    cmd.jerk.x = jer(0);
    cmd.jerk.y = jer(1);
    cmd.jerk.z = jer(2);
    cmd.angular_velocity.x = 0.0;
    cmd.angular_velocity.y = 0.0;
    cmd.angular_velocity.z = 0.0;
    cmd.yaw = yaw;
    cmd.yaw_dot = yaw_dot;
    cmd.vel_norm = vel.norm();
    cmd.acc_norm = acc.norm();
    cmd.kx = {0.0, 0.0, 0.0};
    cmd.kv = {0.0, 0.0, 0.0};
    cmd.trajectory_id = traj_id;
  }

  traj_msg.mpc_horizon = static_cast<uint32_t>(traj_msg.cmds.size());
  return traj_msg;
}

void publishOptimizedTrajectory(const traj_opt::Trajectory & opt_traj,
  const traj_opt::Trajectory & yaw_traj,
  const rclcpp::Publisher<ros_interfaces::msg::MpcPositionCommand>::SharedPtr & pub,
  uint32_t & trajectory_id_counter,
  const std_msgs::msg::Header & header,
  int steps,
  double t_step)
{
  if (pub && steps > 0) {
    pub->publish(
      sampleOptimizedTrajectory(opt_traj, yaw_traj, ++trajectory_id_counter, header, steps, t_step));
  }
}

void publishBackupTrajectory(const traj_opt::Trajectory & backup_traj,
  const rclcpp::Publisher<ros_interfaces::msg::MpcPositionCommand>::SharedPtr & pub,
  uint32_t & trajectory_id_counter,
  const std_msgs::msg::Header & header,
  int steps,
  double t_step,
  double fallback_yaw)
{
  if (!pub || steps <= 0) {
    return;
  }

  ros_interfaces::msg::MpcPositionCommand traj_msg;
  traj_msg.header = header;
  traj_msg.command_flag = ros_interfaces::msg::MpcPositionCommand::BLOCK_COMMAND;
  traj_msg.cmds.resize(steps);

  const uint32_t traj_id = ++trajectory_id_counter;
  for (int i = 0; i < steps; ++i) {
    minco_planner::PlanningDeadline::check();
    double t = i * t_step;
    if (t > backup_traj.getTotalDuration()) {
      t = backup_traj.getTotalDuration();
    }

    Eigen::Vector3d pos = backup_traj.getPos(t);
    Eigen::Vector3d vel = backup_traj.getVel(t);
    Eigen::Vector3d acc = backup_traj.getAcc(t);
    Eigen::Vector3d jer = backup_traj.getJer(t);

    // Force 2D consistency for ground robot.
    pos.z() = 0.0;
    vel.z() = 0.0;
    acc.z() = 0.0;
    jer.z() = 0.0;

    double yaw = fallback_yaw;
    Eigen::Vector3d initial_vel = backup_traj.getVel(0.0);
    if (initial_vel.head<2>().norm() > 1e-4) {
      yaw = std::atan2(initial_vel(1), initial_vel(0));
    }

    auto & cmd = traj_msg.cmds[i];
    cmd.header = traj_msg.header;
    cmd.position.x = pos(0);
    cmd.position.y = pos(1);
    cmd.position.z = 0.0;
    cmd.velocity.x = vel(0);
    cmd.velocity.y = vel(1);
    cmd.velocity.z = 0.0;
    cmd.acceleration.x = acc(0);
    cmd.acceleration.y = acc(1);
    cmd.acceleration.z = 0.0;
    cmd.jerk.x = jer(0);
    cmd.jerk.y = jer(1);
    cmd.jerk.z = 0.0;
    cmd.angular_velocity.x = 0.0;
    cmd.angular_velocity.y = 0.0;
    cmd.angular_velocity.z = 0.0;
    cmd.yaw = yaw;
    cmd.yaw_dot = 0.0;
    cmd.vel_norm = vel.head<2>().norm();
    cmd.acc_norm = acc.head<2>().norm();
    cmd.kx = {0.0, 0.0, 0.0};
    cmd.kv = {0.0, 0.0, 0.0};
    cmd.trajectory_id = traj_id;
  }

  traj_msg.mpc_horizon = static_cast<uint32_t>(traj_msg.cmds.size());
  pub->publish(traj_msg);
}

std::vector<Eigen::Vector3d> getSparseWaypoints(const std::vector<Eigen::Vector3d> & path,
  double max_vel,
  double max_acc,
  bool goal_reached,
  const std::function<bool(const Eigen::Vector3d &, const Eigen::Vector3d &)> & is_line_free,
  const std::function<bool(const Eigen::Vector3d &, const Eigen::Vector3d &)> & is_adjacent_edge_free)
{
  std::vector<Eigen::Vector3d> sparse;
  if (path.empty()) {
    return sparse;
  }

  sparse.push_back(path.front());
  if (path.size() < 2) {
    return sparse;
  }
  const auto direct = [&]() -> std::vector<Eigen::Vector3d> {
    const auto & check = path.size() == 2 && is_adjacent_edge_free ? is_adjacent_edge_free : is_line_free;
    if (check && !check(path.front(), path.back())) {
      return {};
    }
    return {path.front(), path.back()};
  };
  if (path.size() == 2) {
    return direct();
  }

  // 1) Build arc-length mapping
  std::vector<double> accumulated_dist;
  accumulated_dist.resize(path.size(), 0.0);
  for (size_t i = 1; i < path.size(); ++i) {
    minco_planner::PlanningDeadline::check();
    double seg_len = (path[i] - path[i - 1]).head<2>().norm();

    accumulated_dist[i] = accumulated_dist[i - 1] + seg_len;
  }
  const double total_length = accumulated_dist.back();
  if (!(std::isfinite(total_length) && total_length > 1e-3)) {
    return direct();
  }

  // 2) Heuristic trapezoid / triangle velocity profile
  const double v_ref = max_vel;
  const double a_ref = max_acc;

  if (!std::isfinite(v_ref) || !std::isfinite(a_ref) || v_ref <= 1e-6 || a_ref <= 1e-6) {
    return direct();
  }

  const double d_acc_ref = v_ref * v_ref / (2.0 * a_ref);
  double v_peak = v_ref;
  double t_acc = v_ref / a_ref;
  double t_flat = 0.0;

  double t_dec = goal_reached ? t_acc : 0.0;            // 到达全局终点时保留减速段，否则开放式巡航
  const double d_dec = goal_reached ? d_acc_ref : 0.0;  // 末段减速所需距离
  if (total_length > d_acc_ref + d_dec) {
    const double d_flat = total_length - (d_acc_ref + d_dec);
    t_flat = d_flat / v_ref;
  } else {
    if (goal_reached) {
      v_peak = std::sqrt(std::max(0.0, total_length * a_ref));  // 三角形 (加速+减速)
      t_acc = v_peak / a_ref;
      t_dec = t_acc;
      t_flat = 0.0;
    } else {
      v_peak = std::sqrt(std::max(0.0, 2.0 * total_length * a_ref));  // 纯加速 (v^2 = 2as)
      if (v_peak > v_ref) {
        v_peak = v_ref;
        double d_acc = 0.5 * v_peak * v_peak / a_ref;
        t_acc = v_peak / a_ref;
        t_dec = 0.0;
        t_flat = (total_length - d_acc) / v_ref;
      } else {
        t_acc = v_peak / a_ref;
        t_dec = 0.0;
        t_flat = 0.0;
      }
    }
  }

  const double t_total = t_acc + t_flat + std::max(0.0, t_dec);
  if (!(std::isfinite(t_total) && t_total > 1e-6)) {
    return direct();
  }

  auto arcLengthToIndex = [&accumulated_dist](double s) -> size_t {
    const double s_clamped = clampValue(s, 0.0, accumulated_dist.back());
    auto it = std::lower_bound(accumulated_dist.begin(), accumulated_dist.end(), s_clamped);
    if (it == accumulated_dist.begin()) {
      return 0u;
    }
    if (it == accumulated_dist.end()) {
      return accumulated_dist.size() - 1u;
    }
    const size_t idx1 = static_cast<size_t>(std::distance(accumulated_dist.begin(), it));
    const size_t idx0 = idx1 - 1u;
    const double s0 = accumulated_dist[idx0];
    const double s1 = accumulated_dist[idx1];
    if (!(std::isfinite(s0) && std::isfinite(s1)) || (s1 - s0) <= 1e-12) {
      return idx1;
    }
    return ((s_clamped - s0) < (s1 - s_clamped)) ? idx0 : idx1;
  };

  // Helper: find a corner index within (start_idx, end_idx) by max perpendicular distance
  // to the straight segment (start -> end) in 2D.
  auto findCornerIndex = [&path](size_t start_idx, size_t end_idx) -> size_t {
    if (end_idx <= start_idx + 1u) {
      return start_idx;
    }

    const Eigen::Vector2d a = path[start_idx].head<2>();
    const Eigen::Vector2d b = path[end_idx].head<2>();
    const Eigen::Vector2d ab = b - a;
    const double ab2 = ab.squaredNorm();
    if (ab2 <= 1e-12) {
      return (start_idx + end_idx) / 2u;
    }

    double best_dist2 = -1.0;
    size_t best_k = (start_idx + end_idx) / 2u;
    for (size_t k = start_idx + 1u; k < end_idx; ++k) {
      minco_planner::PlanningDeadline::check();
      const Eigen::Vector2d p = path[k].head<2>();
      const double t = clampValue((p - a).dot(ab) / ab2, 0.0, 1.0);
      const Eigen::Vector2d proj = a + t * ab;
      const double dist2 = (p - proj).squaredNorm();
      if (dist2 > best_dist2) {
        best_dist2 = dist2;
        best_k = k;
      }
    }
    return best_k;
  };

  // 3) Build Ideal Indices by time-uniform sampling in trapezoid time, then s(t)->raw index.
  // const double desired_spatial_res = 0.6;
  // const int n_segments_spatial = static_cast<int>(std::ceil(total_length / desired_spatial_res));
  const int n_segments_time = static_cast<int>(std::ceil(t_total / 0.5));
  const int n_segments = std::max(4, n_segments_time);
  const double dt = t_total / static_cast<double>(n_segments);

  std::vector<size_t> target_indices;
  target_indices.reserve(static_cast<size_t>(n_segments + 1));
  target_indices.push_back(0u);

  size_t last_added = 0u;
  for (int i = 1; i < n_segments; ++i) {
    minco_planner::PlanningDeadline::check();
    const double t = static_cast<double>(i) * dt;
    const double s = getDistFromTrapezoid(t, total_length, a_ref, v_peak, t_acc, t_flat, t_dec);
    size_t idx = arcLengthToIndex(s);
    // enforce strictly increasing indices to preserve ordering and avoid duplicates
    idx = std::max(idx, last_added);
    if (idx == last_added) {
      if (idx + 1u < path.size()) {
        idx = idx + 1u;
      }
    }
    if (idx > last_added && idx < path.size()) {
      target_indices.push_back(idx);
      last_added = idx;
    }
  }

  const size_t last_idx = path.size() - 1u;
  if (target_indices.empty() || target_indices.back() != last_idx) {
    target_indices.push_back(last_idx);
  }

  // Subdivide a rejected shortcut at its largest deviation. Both halves
  // need approval. A blocked adjacent pair leaves no valid seed.
  std::reverse(target_indices.begin(), target_indices.end());
  target_indices.pop_back();  // start
  size_t current = 0;
  while (!target_indices.empty()) {
    PlanningDeadline::check();
    const size_t target = target_indices.back();
    const auto & check =
      target == current + 1 && is_adjacent_edge_free ? is_adjacent_edge_free : is_line_free;
    if (check && !check(sparse.back(), path[target])) {
      if (target <= current + 1) {
        return {};
      }
      target_indices.push_back(findCornerIndex(current, target));
      continue;
    }
    target_indices.pop_back();
    if ((path[target] - sparse.back()).head<2>().norm() > 1e-6) {
      sparse.emplace_back(path[target].x(), path[target].y(), 0.);
    }
    current = target;
  }

  return sparse;
}

double LimitLocalVel(const std::vector<Eigen::Vector3d> & sparse_path,
  int seg_idx,
  double global_vmax,
  double deadzone,
  double saturation,
  double min_turn_vel,
  double decay_power)
{
  if (!(std::isfinite(global_vmax) && global_vmax > 0.0)) {
    return 0.0;
  }

  const int n = static_cast<int>(sparse_path.size());
  if (seg_idx < 0 || seg_idx + 2 >= n) {
    return global_vmax;
  }

  const Eigen::Vector2d d1 =
    (sparse_path[static_cast<size_t>(seg_idx + 1)] - sparse_path[static_cast<size_t>(seg_idx)]).head<2>();
  const Eigen::Vector2d d2 =
    (sparse_path[static_cast<size_t>(seg_idx + 2)] - sparse_path[static_cast<size_t>(seg_idx + 1)])
      .head<2>();
  const double n1 = d1.norm();
  const double n2 = d2.norm();
  if (n1 <= 0.2 || n2 <= 0.2) {
    return global_vmax;
  }

  const double dot = clampValue(d1.dot(d2) / (n1 * n2), -1.0, 1.0);
  const double angle = std::acos(dot);
  return calCurvatureDecay(angle, global_vmax, deadzone, saturation, min_turn_vel, decay_power);
}

double ComputeNextSpeed(
  double v_curr, double seg_len, double remain_after, double amax, double local_vmax, double terminal_speed)
{
  if (!(std::isfinite(v_curr) && v_curr >= 0.0)) {
    v_curr = 0.0;
  }
  if (!(std::isfinite(seg_len) && seg_len > 0.0)) {
    return 0.0;
  }

  const double a_safe = std::max(1e-3, std::abs(amax));
  double v_next = std::sqrt(std::max(0.0, v_curr * v_curr + 2.0 * a_safe * seg_len));
  if (std::isfinite(local_vmax) && local_vmax > 0.0) {
    v_next = std::min(v_next, local_vmax);
  }

  const double v_terminal = (std::isfinite(terminal_speed) && terminal_speed > 0.0) ? terminal_speed : 0.0;
  const double v_cap_terminal =
    std::sqrt(std::max(0.0, v_terminal * v_terminal + 2.0 * a_safe * std::max(0.0, remain_after)));
  v_next = std::min(v_next, v_cap_terminal);

  if (!std::isfinite(v_next) || v_next < 0.0) {
    return 0.0;
  }
  return v_next;
}

double ComputeSegmentTime(
  double seg_len, double v_curr, double v_next, double local_vmax, double amax, double min_seg_time)
{
  const double t_min = std::max(1e-3, min_seg_time);
  double t = 0.0;
  const double v_sum = v_curr + v_next;
  if (v_sum > 1e-3) {
    t = 2.0 * seg_len / v_sum;
  } else {
    t = seg_len / 0.1;
  }

  const double a_safe = std::max(1e-3, std::abs(amax));
  const double required_dist = std::abs(v_curr * v_curr - v_next * v_next) / (2.0 * a_safe);
  if (seg_len >= required_dist) {
    const double t_kinematic = std::abs(v_curr - v_next) / a_safe;
    t = std::max(t, t_kinematic);
  }
  if (local_vmax > 1e-6 && std::abs(v_next - local_vmax) < 1e-6 && v_curr < local_vmax - 1e-6) {
    const double d_acc = (local_vmax * local_vmax - v_curr * v_curr) / (2.0 * a_safe);
    if (std::isfinite(d_acc) && d_acc > 0.0 && seg_len > d_acc) {
      const double t_acc = (local_vmax - v_curr) / a_safe;
      const double t_cruise = (seg_len - d_acc) / local_vmax;
      const double t_alt = t_acc + t_cruise;
      if (std::isfinite(t_alt) && t_alt > 0.0) {
        t = std::max(t, t_alt);
      }
    }
  }

  if (!std::isfinite(t) || t < t_min) {
    return t_min;
  }
  return t;
}

void VelPropogation(const std::vector<double> & seg_len, double amax, std::vector<double> & local_vmaxs)
{
  if (seg_len.empty() || local_vmaxs.empty() || seg_len.size() != local_vmaxs.size()) {
    return;
  }

  const int n = static_cast<int>(seg_len.size());
  const double a_safe = std::max(1e-3, std::abs(amax));

  for (int i = n - 2; i >= 0; --i) {
    minco_planner::PlanningDeadline::check();
    const double L = std::max(0.0, seg_len[static_cast<size_t>(i)]);
    const double v_next = std::max(0.0, local_vmaxs[static_cast<size_t>(i + 1)]);
    const double v_cap = std::sqrt(std::max(0.0, v_next * v_next + 2.0 * a_safe * L));
    local_vmaxs[static_cast<size_t>(i)] =
      std::min(std::max(0.0, local_vmaxs[static_cast<size_t>(i)]), v_cap);
  }

  for (int i = 1; i < n; ++i) {
    minco_planner::PlanningDeadline::check();
    const double L = std::max(0.0, seg_len[static_cast<size_t>(i - 1)]);
    const double v_prev = std::max(0.0, local_vmaxs[static_cast<size_t>(i - 1)]);
    const double v_cap = std::sqrt(std::max(0.0, v_prev * v_prev + 2.0 * a_safe * L));
    local_vmaxs[static_cast<size_t>(i)] =
      std::min(std::max(0.0, local_vmaxs[static_cast<size_t>(i)]), v_cap);
  }
}

bool applyShiftedWarmStart(const traj_opt::Trajectory & prev_traj,
  double start_time,
  const std::vector<Eigen::Vector3d> & sparse_path,
  vec_Vec3f & init_ps,
  VecDf & init_ts,
  double max_point_deviation,
  double min_seg_time)
{
  const int N = static_cast<int>(sparse_path.size()) - 1;
  if (N <= 0 || prev_traj.empty() || start_time < 0.0 || init_ps.size() != static_cast<size_t>(N - 1) ||
      init_ts.size() != N) {
    return false;
  }
  const double total_dur = prev_traj.getTotalDuration();
  const double rem_dur = total_dur - start_time;
  if (!std::isfinite(rem_dur) || rem_dur <= min_seg_time) {
    return false;
  }

  const int sample_count = static_cast<int>(std::clamp(std::ceil(rem_dur / 0.05), 16.0, 128.0));
  std::vector<double> sample_ts(sample_count + 1);
  vec_Vec3f sample_ps(sample_count + 1);
  for (int i = 0; i <= sample_count; ++i) {
    sample_ts[i] = i == sample_count ? total_dur : start_time + rem_dur * i / sample_count;
    sample_ps[i] = prev_traj.getPos(sample_ts[i]);
  }

  vec_Vec3f cand_ps = init_ps;
  VecDf cand_ts = init_ts;
  const double max_dist2 = max_point_deviation * max_point_deviation;
  double prev_t = start_time;
  int cursor = 0;
  int matched_segments = 0;
  for (int k = 1; k <= N; ++k) {
    int best_idx = cursor;
    double best_dist2 = (sample_ps[cursor] - sparse_path[k]).head<2>().squaredNorm();
    for (int i = cursor + 1; i <= sample_count; ++i) {
      const double dist2 = (sample_ps[i] - sparse_path[k]).head<2>().squaredNorm();
      if (dist2 < best_dist2) {
        best_dist2 = dist2;
        best_idx = i;
      }
    }

    const double match_t = sample_ts[best_idx];
    if (match_t <= prev_t + 1e-3) {
      return false;
    }
    const bool at_end = best_idx == sample_count;
    if (best_dist2 > max_dist2) {
      if (!at_end || k == 1) {
        return false;
      }
      break;
    }

    if (k < N) {
      cand_ps[k - 1] = sample_ps[best_idx];
    }
    cand_ts(k - 1) = std::max(min_seg_time, match_t - prev_t);
    ++matched_segments;
    if (at_end) {
      break;
    }
    prev_t = match_t;
    cursor = best_idx;
  }

  if (matched_segments == 0) {
    return false;
  }
  init_ps = std::move(cand_ps);
  init_ts = std::move(cand_ts);
  return true;
}

void compensateLeverArm(double v_lidar_x,
  double v_lidar_y,
  double omega_z,
  double yaw,
  double lidar_offset_x,
  double lidar_offset_y,
  double & vx_global,
  double & vy_global,
  double & omega_global)
{
  const double v_body_x = v_lidar_x + omega_z * lidar_offset_y;
  const double v_body_y = v_lidar_y - omega_z * lidar_offset_x;

  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  vx_global = v_body_x * cos_yaw - v_body_y * sin_yaw;
  vy_global = v_body_x * sin_yaw + v_body_y * cos_yaw;
  omega_global = omega_z;
}
}  // namespace minco_planner::utils
