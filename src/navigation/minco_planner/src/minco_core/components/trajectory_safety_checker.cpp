#include "minco_core/components/trajectory_safety_checker.hpp"
#include "minco_core/components/dynamic_guard.hpp"
#include "minco_core/planning_deadline.hpp"

#include "data_structure/base/trajectory.h"
#include "rog_map/query_adapter.hpp"

#include <cmath>
#include <limits>

namespace minco_planner {

void TrajectorySafetyChecker::configure(double safe_dist, double sample_dt, rclcpp::Logger logger)
{
  safe_dist_ = safe_dist;
  sample_dt_ = sample_dt > 1e-6 ? sample_dt : 0.05;
  logger_ = logger;
}

void TrajectorySafetyChecker::setQuery(std::shared_ptr<rog_map::MapQueryInterface> dynamic_query)
{
  dynamic_query_ = std::move(dynamic_query);
}

bool TrajectorySafetyChecker::ensureQueryAvailable() const
{
  if (dynamic_query_) {
    return true;
  }
  RCLCPP_ERROR_THROTTLE(logger_,
    *rclcpp::Clock::make_shared(),
    1000,
    "[MincoPlanner] ROGMap dynamic query is unavailable for trajectory safety check.");
  return false;
}

namespace {

// MINCO uses degree five or seven. Restrict a piece to a time interval
// with de Casteljau subdivision. Its convex hull encloses every position.
struct Curve
{
  Eigen::Matrix<double, 3, 8> points{Eigen::Matrix<double, 3, 8>::Zero()};
  int degree{0};

  void split(double t, Curve & left, Curve & right) const
  {
    auto work = points;
    left.degree = right.degree = degree;
    for (int k = 0; k <= degree; ++k) {
      left.points.col(k) = work.col(0);
      right.points.col(degree - k) = work.col(degree - k);
      for (int i = 0; i < degree - k; ++i) {
        work.col(i) += t * (work.col(i + 1) - work.col(i));
      }
    }
  }

  Curve remaining(double fraction) const
  {
    if (fraction <= 0.) {
      return *this;
    }
    Curve left, right;
    split(std::min(1., fraction), left, right);
    return right;
  }
};

Curve fromPiece(const geometry_utils::Piece & piece)
{
  Curve curve;
  curve.degree = piece.getDegree();
  const auto & c = piece.getCoeffMat();
  // Power coefficient j contributes T^j * C(i,j)/C(n,j) to control i.
  for (int i = 0; i <= curve.degree; ++i) {
    double factor = 1.;
    for (int j = 0; j <= i; ++j) {
      curve.points.col(i) += factor * c.col(curve.degree - j);
      if (j < i) {
        factor *= piece.getDuration() * (i - j) / (curve.degree - j);
      }
    }
  }
  return curve;
}

Curve mpcReference(const traj_opt::Trajectory & traj, double t, double dt)
{
  // The controller evaluates the sample's P/V/A/J cubic for a full nominal
  // interval, including the final one even when the last sample was clipped.
  // The wire format flattens position only. Rotate all derivatives in 3D.
  Eigen::Vector3d p = traj.getPos(t);
  p.z() = 0.;
  const Eigen::Vector3d v = dt * traj.getVel(t);
  const Eigen::Vector3d a = dt * dt * traj.getAcc(t);
  const Eigen::Vector3d j = dt * dt * dt * traj.getJer(t);
  Curve curve;
  curve.degree = 3;
  curve.points.col(0) = p;
  curve.points.col(1) = p + v / 3.;
  curve.points.col(2) = p + 2. * v / 3. + a / 6.;
  curve.points.col(3) = p + v + .5 * a + j / 6.;
  return curve;
}

bool gridClear(const rog_map::MapQueryInterface & map, const Curve & curve)
{
  unsigned left = map.sizeX(), bottom = map.sizeY(), right = 0, top = 0;
  for (int i = 0; i <= curve.degree; ++i) {
    unsigned x, y;
    if (!map.worldToMap(curve.points(0, i), curve.points(1, i), x, y)) {
      return false;
    }
    left = std::min(left, x);
    right = std::max(right, x);
    bottom = std::min(bottom, y);
    top = std::max(top, y);
  }
  if (right - left > 8 || top - bottom > 8) {
    return false;
  }
  for (unsigned y = bottom; y <= top; ++y) {
    for (unsigned x = left; x <= right; ++x) {
      if (!map.isFree(x, y)) {
        return false;
      }
    }
  }
  return true;
}

struct Sweep
{
  const PlanningQuery & map;
  const StaticPriorCostmap * prior;
  double clearance;

  bool clear(const Curve & curve, int depth = 0) const
  {
    PlanningDeadline::check();
    if (!curve.points.allFinite()) {
      return false;
    }
    const auto points = curve.points.leftCols(curve.degree + 1);
    const Eigen::Vector2d lo = points.topRows<2>().rowwise().minCoeff();
    const Eigen::Vector2d hi = points.topRows<2>().rowwise().maxCoeff();
    const double span = (points.rowwise().maxCoeff() - points.rowwise().minCoeff()).maxCoeff();
    // Bound the work per box so cancellation is checked even for long pieces.
    if (span <= 4. * map.query->resolution() && (!prior || gridClear(*prior, curve))) {
      if (map.field) {
        Eigen::Vector2d low = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
        Eigen::Vector2d high = -low;
        for (int i = 0; i <= curve.degree; ++i) {
          const Eigen::Vector2d p = (map.toField * points.col(i)).head<2>();
          low = low.cwiseMin(p);
          high = high.cwiseMax(p);
        }
        if (rog_map::boxHasClearance(*map.field, low, high, clearance + 1e-9)) {
          return true;
        }
      } else if (gridClear(*map.query, curve)) {
        // Non-ROG distance providers have no interpolation data. Require a
        // short interval and clearance over its radius for metric distances.
        const Eigen::Vector2d centre = .5 * (lo + hi);
        unsigned x, y;
        if (!map.query->worldToMap(centre.x(), centre.y(), x, y) || !map.query->isFree(x, y)) {
          return false;
        }
        const auto sample = map.query->query({centre.x(), centre.y(), 0.});
        if (!sample.ok || !std::isfinite(sample.distance)) {
          return false;
        }
        if (span <= .25 * map.query->resolution() && sample.distance > clearance + .5 * (hi - lo).norm()) {
          return true;
        }
      }
    }
    // An ambiguous box must never count as clear at a depth or precision limit.
    if (depth >= 24 || span <= 1e-7) {
      return false;
    }
    Curve first, second;
    curve.split(.5, first, second);
    return clear(first, depth + 1) && clear(second, depth + 1);
  }
};

}  // namespace

bool TrajectorySafetyChecker::checkMoving(const traj_opt::Trajectory & traj,
  const PlanningQuery & query,
  const GuardView & view,
  double progress,
  double horizon) const
{
  const double duration = traj.getTotalDuration();
  if (!(duration > 0 && std::isfinite(duration) && progress >= 0 && progress <= duration + .05 &&
        horizon > 0 && horizon <= view.remaining() + 1e-6))
    return false;
  if (view.snapshot.tracks.empty())
    return true;
  constexpr double slack = .08;
  const char * part = "polynomial";
  auto sweep = [&](auto && self, const Curve & curve, double begin, double end) -> bool {
    PlanningDeadline::check();
    if (end < progress - slack || begin > progress + horizon + slack)
      return true;
    Eigen::Vector2d lo = Eigen::Vector2d::Constant(INFINITY), hi = -lo;
    for (int i = 0; i <= curve.degree; ++i) {
      const Eigen::Vector2d p = (query.toField * curve.points.col(i)).head<2>();
      if (!p.allFinite())
        return false;
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    const GuardView::Motion motion{view.position,
      (query.toField * curve.points.col(0)).head<2>(),
      (query.toField * curve.points.col(curve.degree)).head<2>(),
      0.,
      std::clamp(begin - progress, 0., horizon),
      std::clamp(end - progress, 0., horizon)};
    if (view.clearBox(lo,
          hi,
          std::clamp(begin - progress - slack, 0., horizon),
          std::clamp(end - progress + slack, 0., horizon),
          end - begin <= .0125 ? part : nullptr,
          &motion))
      return true;
    if (end - begin <= .0125)
      return false;
    Curve first, second;
    curve.split(.5, first, second);
    double mid = (begin + end) * .5;
    return self(self, first, begin, mid) && self(self, second, mid, end);
  };
  double t = 0;
  for (const auto & piece : traj) {
    if (piece.getDegree() > 7 || !sweep(sweep, fromPiece(piece), t, t + piece.getDuration()))
      return false;
    t += piece.getDuration();
  }
  part = "mpc";
  for (int i = 0; i < static_cast<int>(std::ceil(duration / sample_dt_)); ++i) {
    t = i * sample_dt_;
    if (t + sample_dt_ >= progress - slack && t <= progress + horizon + slack &&
        !sweep(sweep, mpcReference(traj, t, sample_dt_), t, t + sample_dt_))
      return false;
  }
  part = "hold";
  Curve last;
  last.points.col(0) = traj.getPos(duration);
  last.points(2, 0) = 0.;
  return duration > progress + horizon + slack ||
         sweep(sweep, last, duration, std::max(duration, progress + horizon));
}

bool TrajectorySafetyChecker::checkPoint(const Eigen::Vector3d & pos) const
{
  if (!pos.allFinite() || !ensureQueryAvailable()) {
    return false;
  }
  const auto map = PlanningQuery::capture(dynamic_query_);
  Curve point;
  point.points.col(0) = pos;
  return map.query && Sweep{map, prior_.get(), safe_dist_}.clear(point);
}

bool TrajectorySafetyChecker::checkTrajectory(const traj_opt::Trajectory & traj, double start_time) const
{
  PlanningDeadline::check();
  const double duration = traj.getTotalDuration();
  if (!ensureQueryAvailable() || !std::isfinite(start_time) || !std::isfinite(duration) || duration <= 0. ||
      start_time > duration || !std::isfinite(sample_dt_) || std::ceil(duration / sample_dt_) > 4095.) {
    return false;
  }
  const auto map = PlanningQuery::capture(dynamic_query_);
  if (!map.query || !(map.query->resolution() > 0.)) {
    return false;
  }
  const Sweep sweep{map, prior_.get(), safe_dist_};
  double offset = 0.;
  for (const auto & piece : traj) {
    PlanningDeadline::check();
    const double dt = piece.getDuration();
    if (!(dt > 0.) || piece.getDegree() < 0 || piece.getDegree() > 7 || piece.getCoeffMat().rows() != 3 ||
        !piece.getCoeffMat().allFinite()) {
      return false;
    }
    if (offset + dt >= start_time && !sweep.clear(fromPiece(piece).remaining((start_time - offset) / dt))) {
      return false;
    }
    offset += dt;
  }

  const int intervals = static_cast<int>(std::ceil(duration / sample_dt_));
  for (int i = 0; i < intervals; ++i) {
    PlanningDeadline::check();
    const double t = i * sample_dt_;
    if (t + sample_dt_ > start_time &&
        !sweep.clear(
          mpcReference(traj, std::min(t, duration), sample_dt_).remaining((start_time - t) / sample_dt_))) {
      return false;
    }
  }
  // The last transmitted sample is held directly, with its z set to zero.
  Curve last;
  last.points.col(0) = traj.getPos(duration);
  last.points(2, 0) = 0.;
  return sweep.clear(last);
}

double TrajectorySafetyChecker::getDistance(const Eigen::Vector3d & pos) const
{
  if (!dynamic_query_) {
    return 0.0;
  }
  double dist = 0.0;
  Eigen::Vector3d grad = Eigen::Vector3d::Zero();
  const auto query = dynamic_query_->query(pos);
  dist = query.distance;
  grad = query.gradient;
  (void)grad;
  return query.ok ? dist : std::numeric_limits<double>::quiet_NaN();
}

}  // namespace minco_planner
