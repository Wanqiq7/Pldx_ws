#include "minco_core/components/dynamic_guard.hpp"
#include <algorithm>
#include <cmath>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rog_map/query_adapter.hpp>
#include <stdexcept>

namespace minco_planner {
using Vec = Eigen::Vector2d;
void GuardConfig::validate() const
{
  for (double x :
    {radius, targetRadius, delay, braking, speed, horizon, visibility, timeout, skew, holdTimeout})
    if (!std::isfinite(x) || x <= 0)
      throw std::invalid_argument("Dynamic avoidance requires positive finite calibration");
}

double GuardConfig::targetRadiusFor(const Eigen::Vector3d & size) const
{
  return std::clamp(std::max(targetRadius, .5 * size.head<2>().norm()), .25, .55);
}

double GuardView::remaining() const
{
  return config.horizon - (now - snapshot.stamp);
}

namespace {
double boxPointDistanceSq(const Vec & low, const Vec & high, const Vec & p)
{
  const Vec d = (low - p).cwiseMax(p - high).cwiseMax(0.);
  return d.squaredNorm();
}

double boxSegmentDistanceSq(const Vec & low, const Vec & high, const Vec & a, const Vec & b)
{
  const Vec ab = b - a;
  const double ab_sq = ab.squaredNorm();
  if (!(ab_sq > 1e-12)) {
    return boxPointDistanceSq(low, high, a);
  }
  double knots[6] = {0., 1.};
  int count = 2;
  for (int i = 0; i < 2; ++i) {
    if (std::abs(ab[i]) > 1e-12) {
      for (double bound : {low[i], high[i]}) {
        const double s = (bound - a[i]) / ab[i];
        if (s > 0. && s < 1.) {
          knots[count++] = s;
        }
      }
    }
  }
  std::sort(knots, knots + count);
  double best = std::min(boxPointDistanceSq(low, high, a), boxPointDistanceSq(low, high, b));
  for (int k = 0; k + 1 < count; ++k) {
    const double s0 = knots[k], s1 = knots[k + 1];
    if (s1 - s0 <= 1e-12) {
      continue;
    }
    const Vec mid = a + (.5 * (s0 + s1)) * ab;
    const Vec clamped = mid.cwiseMax(low).cwiseMin(high);
    const double s = std::clamp((clamped - a).dot(ab) / ab_sq, s0, s1);
    best = std::min(best, boxPointDistanceSq(low, high, a + s * ab));
  }
  return best;
}
}  // namespace

bool GuardView::clearBox(const Vec & low,
  const Vec & high,
  double start,
  double end,
  const char * part,
  const Motion * motion) const
{
  if (!low.allFinite() || !high.allFinite() || !(start >= 0 && end >= start))
    return false;
  auto reject = [&](const char * kind,
                  const Vec & center,
                  double radius,
                  double distance,
                  const DBSCANCluster::Track * track = nullptr) {
    if (traceStage && part)
      RCLCPP_INFO(rclcpp::get_logger("dynamic_guard"),
        "[GuardReject] t=%.3f seq=%lu stage=%s part=%s kind=%s track=%d xy=%.4f,%.4f "
        "dt=%.4f,%.4f lo=%.4f,%.4f hi=%.4f,%.4f distance=%.4f radius=%.4f sigma=%.4f hit=%.3f",
        now,
        snapshot.sequence,
        traceStage,
        part,
        kind,
        track ? track->id : -1,
        center.x(),
        center.y(),
        start,
        end,
        low.x(),
        low.y(),
        high.x(),
        high.y(),
        distance,
        radius,
        track ? std::sqrt(track->covariance.trace()) : 0.,
        track ? track->hitStamp : 0.);
    return false;
  };
  for (const auto & track : snapshot.tracks) {
    const double age = now - track.hitStamp;
    if (!(age >= 0.) || !track.position.allFinite() || !track.velocity.allFinite() ||
        !track.size.allFinite())
      return false;
    if (age > track.coastTime())
      continue;

    const Vec centre = track.position.head<2>();
    const double speed = track.velocity.norm();
    const bool moving = speed > .15;
    Vec v = Vec::Zero();
    if (moving)
      v = track.velocity * std::min(1., 2.5 / speed);
    const Vec a = centre + v * (age + start), b = centre + v * (age + end);
    const double hard_radius = config.radius + config.targetRadiusFor(track.size);
    const auto softRadius = [&](double time) {
      return hard_radius + .02 + (moving ? .03 * (age + time) : 0.);
    };
    const double soft_radius = softRadius(end);
    const double distance_sq = boxSegmentDistanceSq(low, high, a, b);
    if (distance_sq > soft_radius * soft_radius) {
      continue;
    }
    if (motion && distance_sq > hard_radius * hard_radius) {
      const Vec initial = motion->initial - (centre + v * (age + motion->initialTime));
      const double initial_distance = initial.norm();
      const Vec from = motion->from - (centre + v * (age + motion->begin));
      const Vec to = motion->to - (centre + v * (age + motion->end));
      // The swept box still certifies the hard boundary, including timing slack.
      if (initial_distance > hard_radius && initial_distance <= softRadius(motion->initialTime) &&
          from.dot(to - from) > 0.) {
        continue;
      }
      const double v_norm = v.norm();
      if (moving && v_norm > 1e-6) {
        const Vec n(-v.y() / v_norm, v.x() / v_norm);
        const double init_lat = n.dot(initial);
        const double from_lat = n.dot(from), to_lat = n.dot(to);
        const bool stepping_out =
          from_lat * (to_lat - from_lat) > 0. && std::abs(to_lat) > std::abs(from_lat) + 1e-4;
        const bool escaped_out =
          init_lat * to_lat > 0. && std::abs(to_lat) >= std::abs(init_lat) + .05 &&
          std::abs(to_lat) >= std::abs(from_lat) - 1e-3 &&
          (std::abs(to_lat) >= hard_radius + .03 || motion->end - motion->begin < .02);
        if (stepping_out || escaped_out) {
          continue;
        }
      }
    }
    return reject(moving ? "moving" : "stationary", centre, soft_radius, std::sqrt(distance_sq), &track);
  }
  return true;
}

bool GuardView::admits(
  double vx, double vy, double time, double offset, const char * part, const Vec * departure) const
{
  const double elapsed = time - now;
  const double age = chassisStamp > 0. ? time - chassisStamp : elapsed;
  if (!(elapsed >= 0 && age >= 0 && age <= .20 && std::abs(offset - progress) <= config.delay &&
        time - snapshot.stamp < config.timeout)) {
    if (traceStage)
      RCLCPP_INFO(rclcpp::get_logger("dynamic_guard"),
        "[GuardInputReject] t=%.6f command=%.6f chassis=%.6f scan=%.6f progress=%.6f expected=%.6f vx=%.4f "
        "vy=%.4f",
        now,
        time,
        chassisStamp,
        snapshot.stamp,
        offset,
        progress,
        vx,
        vy);
    return false;
  }
  // MuJoCo servo saturation is 60 N per axis on 20 kg. Integrate from
  // measured velocity and bound the residual in both axes until issue.
  const Vec initial = position + age * velocity;
  const double displacement = config.enforce ? .5 * std::hypot(3., 3.) * age * age : config.speed * age;
  Vec cmd(vx, vy);
  if (!position.allFinite() || !velocity.allFinite() || !cmd.allFinite() ||
      cmd.norm() > config.speed + 1e-6 || velocity.norm() > config.speed + .1)
    return false;
  const double speed = std::max(velocity.norm(), cmd.norm());
  // At the controller the observation and planning latency has already
  // elapsed. Include the remaining controller and actuator response.
  const double response = config.enforce ? std::min(.12, config.delay) : config.delay;
  const double duration = response + speed / config.braking;
  if (elapsed + duration > remaining())
    return false;
  // Sweep the full stopping footprint against target predictions. Beyond the
  // first two command intervals, static clearance follows the curved reference.
  auto travel = [&](double t) {
    double brake = std::clamp(t - response, 0., speed / config.braking);
    return std::min(t, response) + brake - .5 * config.braking * brake * brake / std::max(speed, 1.e-6);
  };
  for (double t = 0; t < duration; t += .05) {
    const double end = std::min(duration, t + .05);
    Vec lo = initial + velocity * travel(t), hi = lo;
    for (const auto & v : {velocity, cmd}) {
      for (double k : {travel(t), travel(end)}) {
        lo = lo.cwiseMin(initial + v * k);
        hi = hi.cwiseMax(initial + v * k);
      }
    }
    // A smaller forward setpoint cannot put the moving chassis at rest
    // instantaneously. On each non-reversing axis even maximum opposing
    // force needs v²/(2 a) to stop. Retain the full box for reversals.
    if (config.enforce) {
      for (int i = 0; i < 2; ++i) {
        if (velocity[i] * cmd[i] < 0.)
          continue;
        const double v = std::abs(velocity[i]);
        const double dt = std::min(t + age, v / 3.);
        const double minimum = dt * (v - 1.5 * dt);
        if (velocity[i] > 0.)
          lo[i] = std::max(lo[i], position[i] + minimum);
        if (velocity[i] < 0.)
          hi[i] = std::min(hi[i], position[i] - minimum);
      }
    }
    lo.array() -= displacement;
    hi.array() += displacement;
    const Vec & motion_velocity = departure ? *departure : cmd;
    const Motion motion{initial,
      initial + motion_velocity * travel(t),
      initial + motion_velocity * travel(end),
      elapsed,
      t + elapsed,
      end + elapsed};
    if (!clearBox(lo, hi, t + elapsed, end + elapsed, part, &motion))
      return false;
    if (field && t < .10 && !rog_map::boxHasClearance(*field, lo, hi, config.radius)) {
      if (traceStage)
        RCLCPP_INFO(rclcpp::get_logger("dynamic_guard"),
          "[GuardReject] t=%.3f seq=%lu stage=%s part=%s kind=map lo=%.4f,%.4f hi=%.4f,%.4f",
          now,
          snapshot.sequence,
          traceStage,
          part,
          lo.x(),
          lo.y(),
          hi.x(),
          hi.y());
      return false;
    }
  }
  return true;
}

DynamicGuard::DynamicGuard(GuardConfig settings, std::shared_ptr<Gate> execution, Trace trace)
: config(settings), gate(std::move(execution)), trace_(std::move(trace))
{
  config.validate();
  worker_ = std::thread(&DynamicGuard::run, this);
}
DynamicGuard::~DynamicGuard()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
    invalidateLocked();
  }
  cv_.notify_one();
  worker_.join();
}
void DynamicGuard::invalidateLocked()
{
  ++generation_;
  latest_.reset();
  pending_.reset();
  diagnostic_ = {};
  lastStamp_ = 0.;
  if (gate)
    gate->revoke();
}
void DynamicGuard::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  invalidateLocked();
  chassis_.clear();
}
uint64_t DynamicGuard::generation() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return generation_;
}
uint64_t DynamicGuard::dropped() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_;
}
void DynamicGuard::chassis(double stamp, const Eigen::Vector3f & position, const Vec & velocity)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!(stamp > 0.) || !std::isfinite(stamp) || !position.allFinite() || !velocity.allFinite()) {
    invalidateLocked();
    chassis_.clear();
    return;
  }
  if (!chassis_.empty() && stamp <= chassis_.back().stamp)
    return;
  chassis_.push_back({stamp, position, velocity});
  if (chassis_.size() > 64)
    chassis_.pop_front();
}
void DynamicGuard::observe(rog_map::ForegroundObservation input)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!input.valid && !input.instance && !input.stamp) {
    invalidateLocked();
    chassis_.clear();
    return;
  }
  if (input.instance == instance_ && input.epoch < epoch_)
    return;
  if (input.instance != instance_ || input.epoch != epoch_) {
    invalidateLocked();
    instance_ = input.instance;
    epoch_ = input.epoch;
  }
  if (!input.valid || chassis_.empty() || !(input.stamp > 0 && input.odomStamp > 0) ||
      std::abs(input.stamp - input.odomStamp) > config.skew) {
    invalidateLocked();
    return;
  }
  if (input.stamp <= lastStamp_)
    return;
  auto nearest = std::min_element(chassis_.begin(), chassis_.end(), [&](auto & a, auto & b) {
    return std::abs(a.stamp - input.stamp) < std::abs(b.stamp - input.stamp);
  });
  if (std::abs(nearest->stamp - input.stamp) > config.skew) {
    invalidateLocked();
    return;
  }
  if (lastStamp_ && input.stamp - lastStamp_ > config.timeout)
    invalidateLocked();
  lastStamp_ = input.stamp;
  if (pending_)
    ++dropped_;
  auto aligned = *nearest;
  aligned.position.head<2>() += ((input.stamp - aligned.stamp) * aligned.velocity).cast<float>();
  auto after =
    std::lower_bound(chassis_.begin(), chassis_.end(), input.stamp, [](const Chassis & c, double t) {
      return c.stamp < t;
    });
  if (after != chassis_.begin() && after != chassis_.end()) {
    const auto & before = *std::prev(after);
    if (after->stamp - before.stamp <= config.skew) {
      const double u = (input.stamp - before.stamp) / (after->stamp - before.stamp);
      aligned.position = before.position + u * (after->position - before.position);
    }
  }
  pending_ = Work{std::move(input), aligned, generation_};
  cv_.notify_one();
}

bool DynamicGuard::continuouslyStopped(double since) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  double previous = since;
  for (const auto & sample : chassis_) {
    if (sample.stamp <= since)
      continue;
    if (sample.stamp - previous > config.skew || sample.velocity.norm() > .05)
      return false;
    previous = sample.stamp;
  }
  return previous > since;
}

void DynamicGuard::diagnose(std::function<void()> task)
{
  std::lock_guard<std::mutex> lock(mutex_);
  diagnostic_ = std::move(task);
  cv_.notify_one();
}

void DynamicGuard::run()
{
  DBSCANCluster::ForegroundTracker tracker;
  while (true) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [&] {
      return stop_ || pending_.has_value() || diagnostic_;
    });
    if (stop_)
      return;
    if (!pending_) {
      auto task = std::move(diagnostic_);
      diagnostic_ = {};
      lock.unlock();
      task();
      continue;
    }
    auto work = std::move(*pending_);
    pending_.reset();
    lock.unlock();
    auto view = std::make_shared<GuardView>();
    auto & obs = work.input;
    auto & hits = obs.hits;
    hits.erase(std::remove_if(hits.begin(),
                 hits.end(),
                 [&](auto & hit) {
                   return (hit - work.chassis.position).template head<2>().norm() <= config.selfRadius;
                 }),
      hits.end());
    view->snapshot = tracker.update(work.generation, obs.stamp, work.chassis.position, hits);
    view->snapshot.instance = obs.instance;
    view->snapshot.epoch = obs.epoch;
    view->snapshot.frame = obs.frame;
    view->snapshot.mapSequence = obs.mapSequence;
    view->snapshot.coverage = obs.range;
    view->config = config;
    if (trace_)
      view->traceStage = "trajectory";
    view->observation = std::move(obs);
    std::vector<Eigen::Vector3f>().swap(view->observation.hits);
    lock.lock();
    if (work.generation != generation_)
      continue;
    latest_ = view;
    lock.unlock();
    if (trace_)
      trace_(view->snapshot);
  }
}
std::shared_ptr<const GuardView> DynamicGuard::latestObservation() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_;
}

std::shared_ptr<GuardView> DynamicGuard::capture(
  double now, std::shared_ptr<const rog_map::MapSnapshot> field)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (now < lastTime_) {
    invalidateLocked();
    chassis_.clear();
  }
  lastTime_ = now;
  // DDS callbacks for /clock and /chassis/odom may arrive in either order.
  // Use the newest causal measurement, never a future sample.
  const auto chassis = std::find_if(chassis_.rbegin(), chassis_.rend(), [now](const Chassis & c) {
    return c.stamp <= now;
  });
  if (!latest_ || !latest_->snapshot.valid || chassis == chassis_.rend() || !field || field->field_stale ||
      latest_->observation.mapSequence > field->snapshot_sequence ||
      !(now >= latest_->snapshot.stamp && now - latest_->snapshot.stamp < config.timeout &&
        now - chassis->stamp <= .20 && std::abs(field->stamp - latest_->snapshot.stamp) <= config.timeout))
    return {};
  auto view = std::make_shared<GuardView>(*latest_);
  view->field = std::move(field);
  view->now = now;
  view->chassisStamp = chassis->stamp;
  view->position = chassis->position.head<2>().cast<double>();
  view->velocity = chassis->velocity;
  return view;
}

bool DynamicGuard::grant(const std::shared_ptr<const GuardView> & view, uint32_t id, double start)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!latest_ || latest_->snapshot.sequence != view->snapshot.sequence ||
      view->snapshot.generation != generation_)
    return false;
  if (!gate)
    return true;
  const double until =
    std::min({view->now + .25, view->snapshot.stamp + config.timeout, view->chassisStamp + .20});
  const bool granted = gate->grant(
    id,
    start,
    view->now,
    until,
    [view](const Gate::Feedback & command) {
      return view->admits(command.vx, command.vy, command.stamp, command.progress);
    },
    view->snapshot.instance,
    view->snapshot.epoch,
    view->snapshot.generation);
  lock.unlock();
  if (granted && trace_)
    RCLCPP_INFO(rclcpp::get_logger("dynamic_guard"),
      "[GuardPermit] id=%u reference=%.9f issued=%.17g until=%.17g scan=%.9f chassis=%.9f "
      "progress=%.9f gen=%lu epoch=%lu seq=%lu",
      id,
      start,
      view->now,
      until,
      view->snapshot.stamp,
      view->chassisStamp,
      view->progress,
      view->snapshot.generation,
      view->snapshot.epoch,
      view->snapshot.sequence);
  return granted;
}
}  // namespace minco_planner
