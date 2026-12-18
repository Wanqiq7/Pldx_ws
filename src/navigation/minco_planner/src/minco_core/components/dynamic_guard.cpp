#include "minco_core/components/dynamic_guard.hpp"
#include <algorithm>
#include <cmath>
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
  if (delay < .1 || horizon < timeout + delay + speed / braking ||
      speed * (delay + speed / (2 * braking)) + radius >= visibility)
    throw std::invalid_argument("Dynamic avoidance speed exceeds observation or stopping envelope");
}

void GuardConfig::validateProfile(const std::string & profile, bool simulation) const
{
  validate();
  // Only this planar MuJoCo profile has stopping and shadow replay data.
  // New platforms need their own bounds and independent validation.
  if (!simulation || profile != "mujoco_flat_v1" || speed > 1.5 || braking > 2.7 || delay < .2 ||
      horizon > 1.5 || visibility > 3. || timeout > .2 || skew > .08 || targetRadius < .36 ||
      std::abs(radius - .321) > 1.e-6)
    throw std::invalid_argument("No validated dynamic avoidance profile for this platform or speed");
}

void OcclusionMemory::update(GuardView & view)
{
  const auto & frame = view.snapshot;
  if (frame.stamp > stamp_) {
    stamp_ = frame.stamp;
    for (const auto & track : frame.tracks) {
      if (track.hitStamp != frame.stamp)
        continue;
      const GuardView::Region box{
        track.position.head<2>(), std::max(view.config.targetRadius, .5 * track.size.head<2>().norm())};
      auto entry = std::find_if(entries_.begin(), entries_.end(), [&](const Entry & e) {
        return e.id == track.id && e.generation == frame.generation;
      });
      if (entry == entries_.end()) {
        if (entries_.size() >= 128) {
          view.snapshot.valid = false;
          return;
        }
        entries_.push_back({track.id, frame.generation, box, 0});
      } else {
        entry->region = box;
        entry->clearScans = 0;
      }
    }
    for (auto & e : entries_) {
      const bool measured = std::any_of(frame.tracks.begin(), frame.tracks.end(), [&](const auto & t) {
        return e.generation == frame.generation && e.id == t.id && t.hitStamp == frame.stamp;
      });
      if (!measured && view.observation.seesThrough(e.region.center, e.region.radius))
        ++e.clearScans;
      else
        e.clearScans = 0;
    }
    entries_.erase(std::remove_if(entries_.begin(),
                     entries_.end(),
                     [](const Entry & e) {
                       return e.clearScans >= 2;
                     }),
      entries_.end());
  }
  view.occluded.clear();
  for (const auto & e : entries_) {
    if (std::none_of(frame.tracks.begin(), frame.tracks.end(), [&](const auto & t) {
          return e.generation == frame.generation && e.id == t.id && t.hitStamp == frame.stamp;
        }))
      view.occluded.push_back(e.region);
  }
}

double GuardView::remaining() const
{
  return config.horizon - (now - snapshot.stamp);
}

bool GuardView::clearBox(const Vec & low, const Vec & high, double start, double end) const
{
  if (!low.allFinite() || !high.allFinite() || !(start >= 0 && end >= start))
    return false;
  for (const auto & region : occluded) {
    const Vec delta = (low - region.center).cwiseMax(region.center - high).cwiseMax(0.);
    if (delta.norm() <= region.radius + config.radius + .35 + .6)
      return false;
  }
  for (const auto & track : snapshot.tracks) {
    const double age = now - track.hitStamp;
    if (!(age >= 0.) || !track.position.allFinite() || !track.velocity.allFinite() ||
        !track.size.allFinite() || !track.covariance.allFinite())
      return false;
    const Vec centre = track.position.head<2>();
    const bool profiled = config.enforce || track.firstHit > 0.;
    const bool trusted =
      track.confirmed &&
      (!profiled || (track.hitStamp - track.firstHit >= .6 &&
                      (centre - observation.sensor.head<2>().cast<double>()).norm() <= config.visibility));
    Vec v = trusted ? track.velocity : Vec::Zero();
    // The calibrated cart speed bound also applies to noisy CV estimates.
    if (profiled && v.norm() > 1.2)
      v *= 1.2 / v.norm();
    const Vec a = centre + v * (age + start), b = centre + v * (age + end);
    const double dt = age + end;
    // Circumscribe the whole observed box, including rotation. Unconfirmed
    // motion and missing measurements enlarge the possible occupied set.
    // The measured prediction residual already includes filter noise
    // and partial faces. Take the larger envelope, without counting it twice.
    const double residual = profiled ? .35 + (trusted ? .23 * dt : 0.) : .055 + .10 * dt;
    const double uncertainty = std::max(residual, std::sqrt(std::max(0., track.covariance.trace()))) +
                               (trusted ? 1.2 * std::max(0., snapshot.stamp - track.hitStamp) : 1.2 * dt);
    const double radius =
      config.radius + std::max(config.targetRadius, .5 * track.size.head<2>().norm()) + uncertainty;
    Vec separation = (low - a.cwiseMax(b)).cwiseMax(a.cwiseMin(b) - high).cwiseMax(0.);
    if (separation.squaredNorm() <= radius * radius)
      return false;
  }
  return true;
}

bool GuardView::admits(double vx, double vy, double time, double offset) const
{
  const double elapsed = time - now;
  const double age = chassisStamp > 0. ? time - chassisStamp : elapsed;
  if (!(elapsed >= 0 && age >= 0 && age <= config.skew && std::abs(offset - progress) <= config.delay &&
        time - snapshot.stamp < config.timeout))
    return false;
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
  // elapsed. The odometry deadline is at most 80 ms, plus the 20 ms
  // watchdog period, one command cycle and a 10 ms servo sample.
  const double response = config.enforce ? std::min(.12, config.delay) : config.delay;
  const double duration = response + speed / config.braking;
  if (elapsed + duration > remaining())
    return false;
  for (const auto & v : {cmd, velocity}) {
    if (v.norm() < .01)
      continue;
    int sector = rog_map::ForegroundObservation::sector(v.x(), v.y());
    double distance = config.visibility;
    for (int i = -1; i <= 1; ++i)
      distance = std::min(distance, static_cast<double>(observation.range[(sector + 72 + i) % 72]));
    distance -= displacement + (initial - observation.sensor.head<2>().cast<double>()).norm();
    if (speed * (config.delay + .5 * speed / config.braking) + config.radius + .05 >= distance)
      return false;
  }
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
    if (!clearBox(lo, hi, t + elapsed, end + elapsed) ||
        (field && !rog_map::boxHasClearance(*field, lo, hi, config.radius)))
      return false;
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
  occlusions_ = {};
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
    occlusions_ = {};
    invalidateLocked();
    chassis_.clear();
    return;
  }
  if (input.instance == instance_ && input.epoch < epoch_)
    return;
  if (input.instance != instance_ || input.epoch != epoch_) {
    invalidateLocked();
    occlusions_ = {};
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
    std::vector<Eigen::Vector3f>().swap(hits);
    view->observation = std::move(obs);
    lock.lock();
    if (work.generation != generation_)
      continue;
    occlusions_.update(*view);
    latest_ = view;
    lock.unlock();
    if (trace_)
      trace_(view->snapshot);
  }
}
std::shared_ptr<GuardView> DynamicGuard::capture(
  double now, std::shared_ptr<const rog_map::MapSnapshot> field)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (now < lastTime_) {
    occlusions_ = {};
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
        now - chassis->stamp <= config.skew &&
        std::abs(field->stamp - latest_->snapshot.stamp) <= config.timeout))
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
  std::lock_guard<std::mutex> lock(mutex_);
  if (!latest_ || latest_->snapshot.sequence != view->snapshot.sequence ||
      view->snapshot.generation != generation_)
    return false;
  if (gate) {
    return gate->grant(id,
      start,
      view->now,
      std::min({view->now + .09, view->snapshot.stamp + config.timeout, view->chassisStamp + config.skew}),
      [view](const Gate::Feedback & command) {
        return view->admits(command.vx, command.vy, command.stamp, command.progress);
      });
  }
  return true;
}
}  // namespace minco_planner
