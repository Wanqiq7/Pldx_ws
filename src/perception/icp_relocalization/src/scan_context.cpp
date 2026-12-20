#include "icp_relocalization/scan_context.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <sstream>

namespace icp_relocalization::v2 {
namespace {

constexpr uint32_t kCacheMagic = 0x53434958U;  // "SCIX"
constexpr uint32_t kCacheVersion = 1U;

std::vector<Eigen::Vector2d> augmentationShifts(const ScanContextConfig & config)
{
  const double shift = std::max(0.0, config.lateral_shift);
  std::vector<Eigen::Vector2d> shifts{{0.0, 0.0},
    {0.0, -shift},
    {0.0, shift},
    {-shift, -shift},
    {shift, -shift},
    {-shift, shift},
    {shift, shift}};
  const int keep = std::clamp(config.augment_count, 1, static_cast<int>(shifts.size()));
  shifts.resize(static_cast<std::size_t>(keep));
  return shifts;
}

int bestSectorAlignment(const Eigen::VectorXf & query, const Eigen::VectorXf & candidate)
{
  const int sectors = static_cast<int>(query.size());
  if (sectors <= 0 || candidate.size() != query.size()) {
    return 0;
  }
  int best_shift = 0;
  double best_score = -std::numeric_limits<double>::infinity();
  for (int shift = 0; shift < sectors; ++shift) {
    double dot = 0.0;
    double q_norm = 0.0;
    double c_norm = 0.0;
    for (int i = 0; i < sectors; ++i) {
      const double q = static_cast<double>(query((i + shift) % sectors));
      const double c = static_cast<double>(candidate(i));
      dot += q * c;
      q_norm += q * q;
      c_norm += c * c;
    }
    const double score =
      (q_norm > 0.0 && c_norm > 0.0) ? dot / (std::sqrt(q_norm) * std::sqrt(c_norm)) : 0.0;
    if (score > best_score) {
      best_score = score;
      best_shift = shift;
    }
  }
  return best_shift;
}

uint64_t fnv1aHash(const std::string & text)
{
  uint64_t h = 14695981039346656037ULL;
  for (const unsigned char c : text) {
    h ^= static_cast<uint64_t>(c);
    h *= 1099511628211ULL;
  }
  return h;
}

}  // namespace

void ScanContextIndex::configure(const ScanContextConfig & config)
{
  config_ = config;
  config_.num_rings = std::max(1, config_.num_rings);
  config_.num_sectors = std::max(4, config_.num_sectors);
  config_.max_radius = std::max(1.0, config_.max_radius);
  config_.downsample = std::max(0.0, config_.downsample);
  config_.min_bin_points = std::max(1, config_.min_bin_points);
  config_.augment_count = std::clamp(config_.augment_count, 1, 7);
  config_.lateral_shift = std::max(0.0, config_.lateral_shift);
  config_.search_ratio = std::clamp(config_.search_ratio, 0.0, 1.0);
  config_.max_candidates = std::max(1, config_.max_candidates);
  config_.distance_threshold = std::max(0.0, config_.distance_threshold);
}

void ScanContextIndex::clear()
{
  keyframes_.clear();
}

ScanContextDescriptor ScanContextIndex::makeSampledDescriptor(
  const Cloud & sampled, const Eigen::Vector2d & root_shift) const
{
  ScanContextDescriptor descriptor;
  descriptor.image = Eigen::MatrixXf::Zero(config_.num_rings, config_.num_sectors);
  Eigen::MatrixXi counts = Eigen::MatrixXi::Zero(config_.num_rings, config_.num_sectors);
  Eigen::MatrixXf max_z =
    Eigen::MatrixXf::Constant(config_.num_rings, config_.num_sectors, -std::numeric_limits<float>::max());

  const double ring_gap = config_.max_radius / static_cast<double>(config_.num_rings);
  const double sector_gap = (2.0 * kPi) / static_cast<double>(config_.num_sectors);
  for (const auto & point : sampled.points) {
    if (!pointIsFinite(point)) {
      continue;
    }
    const double x = static_cast<double>(point.x) - root_shift.x();
    const double y = static_cast<double>(point.y) - root_shift.y();
    const double z = static_cast<double>(point.z) + config_.lidar_height;
    const double radius = std::hypot(x, y);
    if (radius <= 0.0 || radius > config_.max_radius) {
      continue;
    }
    int ring = static_cast<int>(std::floor(radius / ring_gap));
    ring = std::clamp(ring, 0, config_.num_rings - 1);
    double theta = std::atan2(y, x);
    if (theta < 0.0) {
      theta += 2.0 * kPi;
    }
    int sector = static_cast<int>(std::floor(theta / sector_gap));
    sector = std::clamp(sector, 0, config_.num_sectors - 1);
    counts(ring, sector) += 1;
    max_z(ring, sector) = std::max(max_z(ring, sector), static_cast<float>(z));
  }

  for (int r = 0; r < config_.num_rings; ++r) {
    for (int s = 0; s < config_.num_sectors; ++s) {
      if (counts(r, s) >= config_.min_bin_points) {
        descriptor.image(r, s) = max_z(r, s);
      }
    }
  }
  descriptor.sector_key = descriptor.image.colwise().mean().transpose();
  return descriptor;
}

ScanContextDescriptor ScanContextIndex::makeDescriptor(
  const Cloud & leveled_local_cloud, const Eigen::Vector2d & root_shift) const
{
  const Cloud::Ptr sampled = voxelizeCloud(leveled_local_cloud, config_.downsample);
  return makeSampledDescriptor(*sampled, root_shift);
}

std::vector<ScanContextDescriptor> ScanContextIndex::makeDescriptorVariants(
  const Cloud & leveled_local_cloud) const
{
  std::vector<ScanContextDescriptor> variants;
  if (!config_.enabled) {
    return variants;
  }
  const auto shifts = augmentationShifts(config_);
  variants.reserve(shifts.size());
  const Cloud::Ptr sampled = voxelizeCloud(leveled_local_cloud, config_.downsample);
  for (const auto & shift : shifts) {
    variants.push_back(makeSampledDescriptor(*sampled, shift));
  }
  return variants;
}

void ScanContextIndex::addKeyframe(const Eigen::Matrix4d & map_pose, const Cloud & leveled_local_cloud)
{
  KeyframeEntry entry;
  entry.pose = map_pose;
  entry.variants = makeDescriptorVariants(leveled_local_cloud);
  keyframes_.push_back(std::move(entry));
}

std::pair<double, int> ScanContextIndex::descriptorDistance(
  const ScanContextDescriptor & query, const ScanContextDescriptor & candidate) const
{
  const int sectors = config_.num_sectors;
  const int rings = config_.num_rings;
  if (query.image.rows() != rings || candidate.image.rows() != rings || query.image.cols() != sectors ||
      candidate.image.cols() != sectors) {
    return {std::numeric_limits<double>::max(), 0};
  }

  const int init = bestSectorAlignment(query.sector_key, candidate.sector_key);
  const int radius =
    std::max(0, static_cast<int>(std::ceil(0.5 * config_.search_ratio * static_cast<double>(sectors))));

  Eigen::VectorXd query_norm(sectors);
  Eigen::VectorXd candidate_norm(sectors);
  int query_nonzero = 0;
  for (int sector = 0; sector < sectors; ++sector) {
    double q = 0.0;
    double c = 0.0;
    for (int ring = 0; ring < rings; ++ring) {
      const double x = static_cast<double>(query.image(ring, sector));
      const double y = static_cast<double>(candidate.image(ring, sector));
      q += x * x;
      c += y * y;
    }
    query_norm[sector] = std::sqrt(q);
    candidate_norm[sector] = std::sqrt(c);
    if (query_norm[sector] > 0.0) {
      ++query_nonzero;
    }
  }
  if (query_nonzero == 0) {
    return {1.0, init};
  }

  const bool batch = (2 * radius + 1 >= sectors / 2) && (sectors <= 1024);
  Eigen::MatrixXd dots;
  if (batch) {
    dots.noalias() = query.image.cast<double>().transpose() * candidate.image.cast<double>();
  }

  const auto similarity = [&](const int shift, const bool exact) -> double {
    double sum = 0.0;
    for (int sector = 0; sector < sectors; ++sector) {
      const int q = (sector + shift) % sectors;
      if (query_norm[q] <= 0.0 || candidate_norm[sector] <= 0.0) {
        continue;
      }
      double dot = 0.0;
      if (exact) {
        for (int ring = 0; ring < rings; ++ring) {
          dot +=
            static_cast<double>(query.image(ring, q)) * static_cast<double>(candidate.image(ring, sector));
        }
      } else {
        dot = dots(q, sector);
      }
      sum += dot / (query_norm[q] * candidate_norm[sector]);
    }
    return sum / static_cast<double>(query_nonzero);
  };

  const auto shiftAt = [&](const int offset) -> int {
    int s = (init + offset) % sectors;
    if (s < 0) {
      s += sectors;
    }
    return s;
  };

  double best_sim = -std::numeric_limits<double>::infinity();
  int best_shift = init;
  std::vector<double> approx_scores;
  double approx_best = best_sim;
  if (batch) {
    approx_scores.reserve(static_cast<std::size_t>(2 * radius + 1));
    for (int offset = -radius; offset <= radius; ++offset) {
      const double sim = similarity(shiftAt(offset), false);
      approx_scores.push_back(sim);
      approx_best = std::max(approx_best, sim);
    }
  }

  const double tie_bound =
    64.0 * std::numeric_limits<double>::epsilon() * static_cast<double>(rings + sectors);
  for (int offset = -radius; offset <= radius; ++offset) {
    if (batch && approx_scores[static_cast<std::size_t>(offset + radius)] < approx_best - tie_bound) {
      continue;
    }
    const int shift = shiftAt(offset);
    const double sim = similarity(shift, true);
    if (sim > best_sim) {
      best_sim = sim;
      best_shift = shift;
    }
  }
  return {1.0 - best_sim, best_shift};
}

Cloud::Ptr ScanContextIndex::simulateScan(
  const Cloud & global_map, const Eigen::Matrix4d & T_map_sensor, const MapIndexConfig & cfg)
{
  struct Bin
  {
    float range{std::numeric_limits<float>::infinity()};
    PointXYZ point{};
  };

  const double min_r2 = cfg.min_range * cfg.min_range;
  const double max_r2 = cfg.max_range * cfg.max_range;
  const double fov_down = degreesToRadians(cfg.fov_down_deg);
  const double fov_up = degreesToRadians(cfg.fov_up_deg);
  const double fov_span = std::max(1.0e-3, fov_up - fov_down);
  const Eigen::Matrix3d R_sm = T_map_sensor.block<3, 3>(0, 0).transpose();
  const Eigen::Vector3d t_ms = T_map_sensor.block<3, 1>(0, 3);
  const int az_bins = std::max(36, cfg.azimuth_bins);
  const int el_bins = std::max(8, cfg.elevation_bins);

  Cloud raw;
  std::vector<Bin> bins;
  if (cfg.occlusion) {
    bins.resize(static_cast<std::size_t>(az_bins * el_bins));
  }

  for (const auto & p : global_map.points) {
    if (!pointIsFinite(p)) {
      continue;
    }
    const Eigen::Vector3d pm(p.x, p.y, p.z);
    const Eigen::Vector3d ps = R_sm * (pm - t_ms);
    const double r2 = ps.squaredNorm();
    if (r2 < min_r2 || r2 > max_r2) {
      continue;
    }
    const double xy = std::hypot(ps.x(), ps.y());
    const double elev = std::atan2(ps.z(), xy);
    if (elev < fov_down || elev > fov_up) {
      continue;
    }
    const PointXYZ out_pt(
      static_cast<float>(ps.x()), static_cast<float>(ps.y()), static_cast<float>(ps.z()));
    if (!cfg.occlusion) {
      raw.points.push_back(out_pt);
      continue;
    }
    const float range = static_cast<float>(std::sqrt(r2));
    double az = std::atan2(ps.y(), ps.x());
    if (az < -kPi) {
      az += 2.0 * kPi;
    }
    if (az >= kPi) {
      az -= 2.0 * kPi;
    }
    const int az_idx =
      std::clamp(static_cast<int>(std::floor((az + kPi) / (2.0 * kPi) * static_cast<double>(az_bins))),
        0,
        az_bins - 1);
    const int el_idx =
      std::clamp(static_cast<int>(std::floor((elev - fov_down) / fov_span * static_cast<double>(el_bins))),
        0,
        el_bins - 1);
    const std::size_t idx = static_cast<std::size_t>(el_idx * az_bins + az_idx);
    if (range < bins[idx].range) {
      bins[idx].range = range;
      bins[idx].point = out_pt;
    }
  }

  if (cfg.occlusion) {
    raw.points.reserve(bins.size());
    for (const auto & b : bins) {
      if (std::isfinite(b.range)) {
        raw.points.push_back(b.point);
      }
    }
  }
  raw.width = static_cast<uint32_t>(raw.points.size());
  raw.height = 1U;
  raw.is_dense = true;
  return voxelizeCloud(raw, cfg.scan_voxel);
}

std::string ScanContextIndex::computeCachePath(const std::string & map_fingerprint,
  const ScanContextConfig & sc_cfg,
  const MapIndexConfig & idx_cfg) const
{
  std::ostringstream oss;
  oss << map_fingerprint << "|r=" << sc_cfg.num_rings << "|s=" << sc_cfg.num_sectors
      << "|mr=" << sc_cfg.max_radius << "|ds=" << sc_cfg.downsample << "|lh=" << sc_cfg.lidar_height
      << "|aug=" << sc_cfg.augment_count << "|ls=" << sc_cfg.lateral_shift << "|step=" << idx_cfg.grid_step
      << "|sh=" << idx_cfg.sensor_height_above_ground
      << "|fz=" << (std::isfinite(idx_cfg.fixed_sensor_z) ? idx_cfg.fixed_sensor_z : -9999.0)
      << "|fov=" << idx_cfg.fov_down_deg << "," << idx_cfg.fov_up_deg << "|rng=" << idx_cfg.min_range << ","
      << idx_cfg.max_range << "|occ=" << (idx_cfg.occlusion ? 1 : 0) << "|sv=" << idx_cfg.scan_voxel
      << "|mkf=" << idx_cfg.max_keyframes;
  for (double b : idx_cfg.bounds) {
    oss << "|b=" << b;
  }
  const uint64_t hash = fnv1aHash(oss.str());
  std::ostringstream name;
  name << "sc_" << std::hex << hash << ".scidx";
  return (std::filesystem::path(idx_cfg.cache_dir) / name.str()).string();
}

bool ScanContextIndex::tryLoadCache(const std::string & cache_path)
{
  std::ifstream in(cache_path, std::ios::binary);
  if (!in.is_open()) {
    return false;
  }
  uint32_t magic = 0;
  uint32_t version = 0;
  int32_t rings = 0;
  int32_t sectors = 0;
  uint32_t count = 0;
  in.read(reinterpret_cast<char *>(&magic), sizeof(magic));
  in.read(reinterpret_cast<char *>(&version), sizeof(version));
  in.read(reinterpret_cast<char *>(&rings), sizeof(rings));
  in.read(reinterpret_cast<char *>(&sectors), sizeof(sectors));
  in.read(reinterpret_cast<char *>(&count), sizeof(count));
  if (!in || magic != kCacheMagic || version != kCacheVersion || rings != config_.num_rings ||
      sectors != config_.num_sectors || count == 0 || count > 20000U) {
    return false;
  }

  std::vector<KeyframeEntry> loaded;
  loaded.reserve(count);
  for (uint32_t i = 0; i < count; ++i) {
    KeyframeEntry entry;
    double pose_data[16];
    in.read(reinterpret_cast<char *>(pose_data), sizeof(pose_data));
    entry.pose = Eigen::Map<const Eigen::Matrix4d>(pose_data);
    uint32_t var_count = 0;
    in.read(reinterpret_cast<char *>(&var_count), sizeof(var_count));
    if (!in || var_count == 0 || var_count > 16U) {
      return false;
    }
    entry.variants.resize(var_count);
    for (uint32_t v = 0; v < var_count; ++v) {
      auto & desc = entry.variants[v];
      desc.image.resize(rings, sectors);
      desc.sector_key.resize(sectors);
      in.read(reinterpret_cast<char *>(desc.image.data()),
        static_cast<std::streamsize>(rings * sectors * sizeof(float)));
      in.read(reinterpret_cast<char *>(desc.sector_key.data()),
        static_cast<std::streamsize>(sectors * sizeof(float)));
      if (!in) {
        return false;
      }
    }
    loaded.push_back(std::move(entry));
  }
  keyframes_ = std::move(loaded);
  return !keyframes_.empty();
}

bool ScanContextIndex::saveCache(const std::string & cache_path) const
{
  const std::filesystem::path path(cache_path);
  std::error_code ec;
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) {
      return false;
    }
  }
  const std::filesystem::path tmp_path = path.string() + ".tmp";
  std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
  if (!out.is_open()) {
    return false;
  }
  const uint32_t magic = kCacheMagic;
  const uint32_t version = kCacheVersion;
  const int32_t rings = config_.num_rings;
  const int32_t sectors = config_.num_sectors;
  const uint32_t count = static_cast<uint32_t>(keyframes_.size());
  out.write(reinterpret_cast<const char *>(&magic), sizeof(magic));
  out.write(reinterpret_cast<const char *>(&version), sizeof(version));
  out.write(reinterpret_cast<const char *>(&rings), sizeof(rings));
  out.write(reinterpret_cast<const char *>(&sectors), sizeof(sectors));
  out.write(reinterpret_cast<const char *>(&count), sizeof(count));

  for (const auto & entry : keyframes_) {
    out.write(
      reinterpret_cast<const char *>(entry.pose.data()), static_cast<std::streamsize>(16 * sizeof(double)));
    const uint32_t var_count = static_cast<uint32_t>(entry.variants.size());
    out.write(reinterpret_cast<const char *>(&var_count), sizeof(var_count));
    for (const auto & desc : entry.variants) {
      out.write(reinterpret_cast<const char *>(desc.image.data()),
        static_cast<std::streamsize>(rings * sectors * sizeof(float)));
      out.write(reinterpret_cast<const char *>(desc.sector_key.data()),
        static_cast<std::streamsize>(sectors * sizeof(float)));
    }
  }
  out.close();
  if (!out) {
    std::filesystem::remove(tmp_path, ec);
    return false;
  }
  std::filesystem::rename(tmp_path, path, ec);
  if (ec) {
    std::filesystem::remove(tmp_path, ec);
    return false;
  }
  return true;
}

bool ScanContextIndex::buildFromGlobalCloud(const Cloud & global_map,
  const std::string & map_fingerprint,
  const ScanContextConfig & sc_cfg,
  const MapIndexConfig & idx_cfg)
{
  configure(sc_cfg);
  clear();
  if (!config_.enabled || global_map.empty()) {
    return false;
  }

  std::string cache_path;
  if (idx_cfg.enable_disk_cache && !map_fingerprint.empty() && !idx_cfg.cache_dir.empty()) {
    cache_path = computeCachePath(map_fingerprint, config_, idx_cfg);
    if (tryLoadCache(cache_path)) {
      return true;
    }
  }

  // Downsample global map slightly for fast scan simulation while preserving walls & terrain.
  const Cloud::Ptr sim_map =
    voxelizeCloud(global_map, std::min(0.15, std::max(0.08, idx_cfg.scan_voxel * 0.5)));
  if (!sim_map || sim_map->empty()) {
    return false;
  }

  // Compute occupied 2D cells and estimate local floor height per cell.
  double step = std::max(0.5, idx_cfg.grid_step);
  const bool has_bounds = idx_cfg.bounds.size() == 4U && idx_cfg.bounds[0] < idx_cfg.bounds[1] &&
                          idx_cfg.bounds[2] < idx_cfg.bounds[3];

  struct CellStats
  {
    std::vector<float> z_values;
  };

  auto collectCells = [&](const double cell_step) {
    std::map<std::pair<int, int>, CellStats> cells;
    for (const auto & p : sim_map->points) {
      if (has_bounds && (p.x < idx_cfg.bounds[0] || p.x > idx_cfg.bounds[1] || p.y < idx_cfg.bounds[2] ||
                          p.y > idx_cfg.bounds[3])) {
        continue;
      }
      const int ix = static_cast<int>(std::floor(static_cast<double>(p.x) / cell_step));
      const int iy = static_cast<int>(std::floor(static_cast<double>(p.y) / cell_step));
      cells[{ix, iy}].z_values.push_back(p.z);
    }
    return cells;
  };

  auto cells = collectCells(step);
  const int max_kf = std::max(16, idx_cfg.max_keyframes);
  while (static_cast<int>(cells.size()) > max_kf * 2 && step < 12.0) {
    step *= 1.25;
    cells = collectCells(step);
  }

  std::vector<Eigen::Vector3d> sample_positions;
  sample_positions.reserve(cells.size());
  for (auto & kv : cells) {
    auto & zs = kv.second.z_values;
    if (zs.size() < 4U) {
      continue;
    }
    const double cx = (static_cast<double>(kv.first.first) + 0.5) * step;
    const double cy = (static_cast<double>(kv.first.second) + 0.5) * step;
    double cz = idx_cfg.fixed_sensor_z;
    if (!std::isfinite(cz)) {
      const std::size_t q10 = zs.size() / 10U;
      std::nth_element(zs.begin(), zs.begin() + static_cast<std::ptrdiff_t>(q10), zs.end());
      cz = static_cast<double>(zs[q10]) + idx_cfg.sensor_height_above_ground;
    }
    sample_positions.emplace_back(cx, cy, cz);
  }

  if (static_cast<int>(sample_positions.size()) > max_kf) {
    // Deterministically stride down to max_kf.
    std::vector<Eigen::Vector3d> strided;
    strided.reserve(static_cast<std::size_t>(max_kf));
    const double stride = static_cast<double>(sample_positions.size()) / static_cast<double>(max_kf);
    for (int i = 0; i < max_kf; ++i) {
      const std::size_t idx =
        std::min(sample_positions.size() - 1U, static_cast<std::size_t>(std::floor(i * stride)));
      strided.push_back(sample_positions[idx]);
    }
    sample_positions.swap(strided);
  }

  std::vector<std::optional<KeyframeEntry>> built(sample_positions.size());
  const double clearance_r2 = idx_cfg.sensor_clearance_radius * idx_cfg.sensor_clearance_radius;

#pragma omp parallel for schedule(dynamic)
  for (std::size_t i = 0; i < sample_positions.size(); ++i) {
    const Eigen::Vector3d & pos = sample_positions[i];
    if (idx_cfg.sensor_clearance_radius > 0.0 && idx_cfg.max_clearance_points > 0) {
      int blocked = 0;
      for (const auto & p : sim_map->points) {
        const double dx = static_cast<double>(p.x) - pos.x();
        const double dy = static_cast<double>(p.y) - pos.y();
        const double dz = std::abs(static_cast<double>(p.z) - pos.z());
        if (dz < 0.25 && (dx * dx + dy * dy) < clearance_r2) {
          ++blocked;
          if (blocked > idx_cfg.max_clearance_points) {
            break;
          }
        }
      }
      if (blocked > idx_cfg.max_clearance_points) {
        continue;
      }
    }

    const Eigen::Matrix4d pose = yawGuess(0.0, pos);
    const Cloud::Ptr scan = simulateScan(*sim_map, pose, idx_cfg);
    if (!scan || static_cast<int>(scan->size()) < idx_cfg.min_scan_points) {
      continue;
    }
    KeyframeEntry entry;
    entry.pose = pose;
    entry.variants = makeDescriptorVariants(*scan);
    if (!entry.variants.empty()) {
      built[i] = std::move(entry);
    }
  }

  keyframes_.reserve(sample_positions.size());
  for (auto & item : built) {
    if (item.has_value()) {
      keyframes_.push_back(std::move(*item));
    }
  }

  if (!keyframes_.empty() && !cache_path.empty()) {
    saveCache(cache_path);
  }
  return !keyframes_.empty();
}

std::vector<PlaceCandidate> ScanContextIndex::query(const Cloud & leveled_local_cloud,
  const std::optional<Eigen::Vector3d> & center,
  const double radius,
  const std::vector<double> & region_bounds,
  const int max_results) const
{
  std::vector<PlaceCandidate> out;
  if (!config_.enabled || leveled_local_cloud.empty() || keyframes_.empty()) {
    return out;
  }

  const ScanContextDescriptor query_desc = makeDescriptor(leveled_local_cloud, Eigen::Vector2d::Zero());
  const bool use_radius = center.has_value() && std::isfinite(radius) && radius > 0.0;
  const bool use_region = region_bounds.size() == 4U && region_bounds[0] < region_bounds[1] &&
                          region_bounds[2] < region_bounds[3];
  const double radius2 = radius * radius;

  std::vector<std::size_t> candidate_indices;
  candidate_indices.reserve(keyframes_.size());
  for (std::size_t i = 0; i < keyframes_.size(); ++i) {
    const Eigen::Vector3d pos = keyframes_[i].pose.block<3, 1>(0, 3);
    if (use_radius) {
      const Eigen::Vector2d dxy = pos.head<2>() - center->head<2>();
      if (dxy.squaredNorm() > radius2) {
        continue;
      }
    }
    if (use_region) {
      if (pos.x() < region_bounds[0] || pos.x() > region_bounds[1] || pos.y() < region_bounds[2] ||
          pos.y() > region_bounds[3]) {
        continue;
      }
    }
    candidate_indices.push_back(i);
  }
  if (candidate_indices.empty()) {
    return out;
  }

  std::vector<PlaceCandidate> scored(candidate_indices.size());
#pragma omp parallel for schedule(static)
  for (std::size_t idx = 0; idx < candidate_indices.size(); ++idx) {
    const std::size_t kf_i = candidate_indices[idx];
    const auto & entry = keyframes_[kf_i];
    double best_dist = std::numeric_limits<double>::infinity();
    int best_shift = 0;
    for (const auto & variant : entry.variants) {
      const auto [dist, shift] = descriptorDistance(query_desc, variant);
      if (std::isfinite(dist) && dist < best_dist) {
        best_dist = dist;
        best_shift = shift;
      }
    }
    PlaceCandidate cand;
    cand.keyframe_index = static_cast<int>(kf_i);
    cand.keyframe_pose = entry.pose;
    cand.descriptor_distance = best_dist;
    cand.descriptor_score = std::isfinite(best_dist) ? (1.0 - best_dist) : 0.0;
    cand.yaw_seed_rad = normalizeAngle(
      -static_cast<double>(best_shift) * (2.0 * kPi) / static_cast<double>(config_.num_sectors));
    scored[idx] = cand;
  }

  out.reserve(scored.size());
  for (const auto & c : scored) {
    if (std::isfinite(c.descriptor_distance)) {
      out.push_back(c);
    }
  }

  std::sort(out.begin(), out.end(), [](const PlaceCandidate & lhs, const PlaceCandidate & rhs) {
    if (std::abs(lhs.descriptor_distance - rhs.descriptor_distance) > 1.0e-12) {
      return lhs.descriptor_distance < rhs.descriptor_distance;
    }
    return lhs.keyframe_index < rhs.keyframe_index;
  });

  const int limit = max_results > 0 ? max_results : config_.max_candidates;
  if (static_cast<int>(out.size()) > limit) {
    out.resize(static_cast<std::size_t>(limit));
  }
  return out;
}

std::vector<Eigen::Vector3d> ScanContextIndex::keyframePositions() const
{
  std::vector<Eigen::Vector3d> out;
  out.reserve(keyframes_.size());
  for (const auto & entry : keyframes_) {
    out.push_back(entry.pose.block<3, 1>(0, 3));
  }
  return out;
}

}  // namespace icp_relocalization::v2
