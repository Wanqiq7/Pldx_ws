#include "foreground_tracker.hpp"
#include "dbscan_cluster.hpp"
#include "kalman_tracker.hpp"
#include <algorithm>
#include <cmath>

namespace DBSCANCluster {
struct ForegroundTracker::Impl
{
  KalmanTracker filter;
  TrackSnapshot last;
  Impl()
  {
    TrackerConfig config;
    config.max_missed_frames = 10;
    config.r_pos_x = config.r_pos_y = 0.016f;
    config.q_pos_x = config.q_pos_y = 0.0002f;
    config.q_vel_x = config.q_vel_y = 0.0003f;
    config.constantVelocity = true;
    config.dt_default = 0.2f;
    filter.configure(config);
  }
};

ForegroundTracker::ForegroundTracker() : impl_(std::make_unique<Impl>())
{
}
ForegroundTracker::~ForegroundTracker() = default;

TrackSnapshot ForegroundTracker::update(uint64_t generation,
  double stamp,
  const Eigen::Vector3f & origin,
  const std::vector<Eigen::Vector3f> & hits)
{
  if (!origin.allFinite() || !std::isfinite(stamp) || stamp <= 0 || generation < impl_->last.generation)
    return {};
  if (generation != impl_->last.generation)
    impl_ = std::make_unique<Impl>();
  auto & prev = impl_->last;
  if (stamp <= prev.stamp)
    return {};
  const double dt = stamp - prev.stamp;
  if (prev.valid && dt > 0.30) {
    auto sequence = prev.sequence;
    impl_ = std::make_unique<Impl>();
    impl_->last.sequence = sequence;
    return update(generation, stamp, origin, hits);
  }
  TrackSnapshot result;
  result.generation = generation;
  result.sequence = prev.sequence + 1;
  result.stamp = stamp;
  result.valid = true;
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->reserve(hits.size());
  for (const auto & p : hits) {
    if (!p.allFinite())
      return {};
    const Eigen::Vector3f relative = p - origin;
    cloud->emplace_back(relative.x(), relative.y(), relative.z());
  }
  ClusterConfig config;
  config.z_min = -2;
  config.z_max = 2;
  config.min_cluster_size = 4;
  config.max_cluster_size = 3000;
  // Partial faces on the same 0.5 m cart can be separated by gaps in the foreground mask.
  config.cluster_tolerance = .72f;  // diagonal of the 0.5 m footprint, rounded up
  config.dbscan_min_points = 3;
  config.min_valid_size = 0.009f;
  DBSCANClusterAlg cluster;
  cluster.configure(config);
  std::vector<Detected_Obj> objects;
  cluster.processCloud(cloud, objects);
  objects.erase(std::remove_if(objects.begin(),
                  objects.end(),
                  [&](auto & obj) {
                    const float distance = obj.centroid.template head<2>().norm();
                    return obj.pointCount < (distance < 2.f ? 8 : 4);
                  }),
    objects.end());
  for (auto & obj : objects)
    obj.centroid += origin;
  const auto measured = objects.size();
  impl_->filter.update(objects, static_cast<float>(dt));
  for (size_t i = 0; i < measured; ++i) {
    const auto & obj = objects[i];
    result.tracks.push_back({obj.track_id,
      stamp,
      obj.centroid.cast<double>(),
      {obj.vx, obj.vy},
      obj.size.cast<double>(),
      obj.orientation.cast<double>(),
      obj.covariance.cast<double>(),
      obj.dynamic_confirmed,
      stamp});
    for (const auto & prior : prev.tracks)
      if (prior.id == obj.track_id && stamp - prior.hitStamp <= .30)
        result.tracks.back().firstHit = prior.firstHit;
  }
  for (const auto & old : prev.tracks) {
    if (stamp - old.hitStamp <= 0.50 &&
        std::none_of(result.tracks.begin(), result.tracks.end(), [&](const auto & track) {
          return track.id == old.id;
        }))
      result.tracks.push_back(old);
  }
  prev = result;
  return result;
}
}  // namespace DBSCANCluster
