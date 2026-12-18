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
    {radius, target_radius, delay, braking, speed, horizon, visibility, timeout, skew, hold_timeout})
    if (!std::isfinite(x) || x <= 0)
      throw std::invalid_argument("Dynamic avoidance requires positive finite calibration");
  if (delay < .1 || horizon < timeout + delay + speed / braking ||
      speed * (delay + speed / (2 * braking)) + radius >= visibility)
    throw std::invalid_argument("Dynamic avoidance speed exceeds observation or stopping envelope");
}

double GuardView::remaining() const
{
  return config.horizon - (now - snapshot.stamp);
}

bool GuardView::clearBox(const Vec & low, const Vec & high, double start, double end) const
{
  if (!low.allFinite() || !high.allFinite() || !(start >= 0 && end >= start))
    return false;
  for (const auto & track : snapshot.tracks) {
    const double age = now - track.hit_stamp;
    if (!(age >= 0.) || !track.position.allFinite() || !track.velocity.allFinite() ||
        !track.size.allFinite() || !track.covariance.allFinite())
      return false;
    const Vec centre = track.position.head<2>();
    const Vec v = track.confirmed ? track.velocity : Vec::Zero();
    const Vec a = centre + v * (age + start), b = centre + v * (age + end);
    const double dt = age + end;
    // Circumscribe the whole observed box, including rotation. Unconfirmed
    // motion and missing measurements enlarge the possible occupied set.
    const double uncertainty =
      .055 + .10 * dt + std::min(.15, std::sqrt(std::max(0., track.covariance.trace()))) +
      (track.confirmed ? 1.2 * std::max(0., snapshot.stamp - track.hit_stamp) : 1.2 * dt);
    const double radius =
      config.radius + std::max(config.target_radius, .5 * track.size.head<2>().norm()) + uncertainty;
    Vec separation = (low - a.cwiseMax(b)).cwiseMax(a.cwiseMin(b) - high).cwiseMax(0.);
    if (separation.squaredNorm() <= radius * radius)
      return false;
  }
  return true;
}

bool GuardView::admits(double vx, double vy) const
{
  Vec cmd(vx, vy);
  if (!position.allFinite() || !velocity.allFinite() || !cmd.allFinite() ||
      cmd.norm() > config.speed + 1e-6 || velocity.norm() > config.speed + .1)
    return false;
  const double speed = std::max(velocity.norm(), cmd.norm());
  const double duration = config.delay + speed / config.braking;
  if (duration > remaining())
    return false;
  for (const auto & v : {cmd, velocity}) {
    if (v.norm() < .01)
      continue;
    int sector = rog_map::ForegroundObservation::sector(v.x(), v.y());
    double distance = config.visibility;
    for (int i = -1; i <= 1; ++i)
      distance = std::min(distance, static_cast<double>(observation.range[(sector + 72 + i) % 72]));
    distance -= (position - observation.sensor.head<2>().cast<double>()).norm();
    if (speed * (config.delay + .5 * speed / config.braking) + config.radius + .05 >= distance)
      return false;
  }
  auto travel = [&](double t) {
    double brake = std::clamp(t - config.delay, 0., speed / config.braking);
    return std::min(t, config.delay) + brake - .5 * config.braking * brake * brake / std::max(speed, 1.e-6);
  };
  for (double t = 0; t < duration; t += .05) {
    const double end = std::min(duration, t + .05);
    Vec lo = position + velocity * travel(t), hi = lo;
    for (const auto & v : {velocity, cmd}) {
      for (double k : {travel(t), travel(end)}) {
        lo = lo.cwiseMin(position + v * k);
        hi = hi.cwiseMax(position + v * k);
      }
    }
    if (!clearBox(lo, hi, t, end) || (field && !rog_map::boxHasClearance(*field, lo, hi, config.radius)))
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
  last_stamp_ = 0.;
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
  if (!input.valid || chassis_.empty() || !(input.stamp > 0 && input.odom_stamp > 0) ||
      std::abs(input.stamp - input.odom_stamp) > config.skew) {
    invalidateLocked();
    return;
  }
  if (input.stamp <= last_stamp_)
    return;
  auto nearest = std::min_element(chassis_.begin(), chassis_.end(), [&](auto & a, auto & b) {
    return std::abs(a.stamp - input.stamp) < std::abs(b.stamp - input.stamp);
  });
  if (std::abs(nearest->stamp - input.stamp) > config.skew) {
    invalidateLocked();
    return;
  }
  if (last_stamp_ && input.stamp - last_stamp_ > config.timeout)
    invalidateLocked();
  last_stamp_ = input.stamp;
  if (pending_)
    ++dropped_;
  pending_ = Work{std::move(input), *nearest, generation_};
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
                   return (hit - work.chassis.position).template head<2>().norm() <= config.radius;
                 }),
      hits.end());
    view->snapshot = tracker.update(work.generation, obs.stamp, work.chassis.position, hits);
    view->config = config;
    std::vector<Eigen::Vector3f>().swap(hits);
    view->observation = std::move(obs);
    lock.lock();
    if (work.generation != generation_)
      continue;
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
  if (now < last_time_) {
    invalidateLocked();
    chassis_.clear();
  }
  last_time_ = now;
  if (!latest_ || !latest_->snapshot.valid || chassis_.empty() || !field || field->field_stale ||
      latest_->observation.map_sequence > field->snapshot_sequence ||
      !(now >= latest_->snapshot.stamp && now - latest_->snapshot.stamp < config.timeout &&
        now >= chassis_.back().stamp && now - chassis_.back().stamp <= config.skew &&
        std::abs(field->stamp - latest_->snapshot.stamp) <= config.timeout))
    return {};
  auto view = std::make_shared<GuardView>(*latest_);
  view->field = std::move(field);
  view->now = now;
  view->position = chassis_.back().position.head<2>().cast<double>();
  view->velocity = chassis_.back().velocity;
  return view;
}

bool DynamicGuard::grant(const std::shared_ptr<const GuardView> & view, uint32_t id, double start)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (view->snapshot.generation != generation_)
    return false;
  if (gate) {
    return gate->grant(id,
      start,
      view->now,
      std::min(view->now + .09, view->snapshot.stamp + config.timeout),
      [view](double vx, double vy) {
        return view->admits(vx, vy);
      });
  }
  return true;
}
}  // namespace minco_planner
