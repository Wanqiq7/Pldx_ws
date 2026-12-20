#include "minco_core/static_prior_costmap.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace minco_planner {

namespace {

constexpr double kDistanceInf = 1.0e18;

std::string readPgmToken(std::istream & input)
{
  while (input) {
    const int next = input.peek();
    if (next == std::char_traits<char>::eof()) {
      return {};
    }
    if (std::isspace(static_cast<unsigned char>(next))) {
      input.get();
      continue;
    }
    if (next == '#') {
      input.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
      continue;
    }
    break;
  }

  std::string token;
  while (input) {
    const int next = input.peek();
    if (next == std::char_traits<char>::eof() || std::isspace(static_cast<unsigned char>(next)) ||
        next == '#') {
      break;
    }
    token.push_back(static_cast<char>(input.get()));
  }
  return token;
}

int parsePgmInt(const std::string & token, const char * field, const std::string & path)
{
  if (token.empty()) {
    throw std::runtime_error("[StaticPriorCostmap] missing PGM " + std::string(field) + " in '" + path + "'");
  }
  size_t parsed = 0;
  int value = 0;
  try {
    value = std::stoi(token, &parsed);
  } catch (const std::exception &) {
    throw std::runtime_error(
      "[StaticPriorCostmap] invalid PGM " + std::string(field) + " '" + token + "' in '" + path + "'");
  }
  if (parsed != token.size()) {
    throw std::runtime_error(
      "[StaticPriorCostmap] invalid PGM " + std::string(field) + " '" + token + "' in '" + path + "'");
  }
  return value;
}

std::vector<uint8_t> loadPgmPixels(const std::string & path, int & width, int & height)
{
  std::ifstream input(path, std::ios::binary);
  if (!input.is_open()) {
    throw std::runtime_error("[StaticPriorCostmap] cannot open PGM file '" + path + "'");
  }

  const std::string magic = readPgmToken(input);
  if (magic != "P5" && magic != "P2") {
    throw std::runtime_error(
      "[StaticPriorCostmap] unsupported PGM format '" + magic + "' in '" + path + "' (expected P5 or P2)");
  }

  width = parsePgmInt(readPgmToken(input), "width", path);
  height = parsePgmInt(readPgmToken(input), "height", path);
  const int max_value = parsePgmInt(readPgmToken(input), "maximum gray value", path);
  if (width <= 0 || height <= 0) {
    throw std::runtime_error("[StaticPriorCostmap] PGM dimensions must be positive in '" + path + "'");
  }
  if (max_value <= 0 || max_value > 255) {
    throw std::runtime_error(
      "[StaticPriorCostmap] PGM maximum gray value must be in [1, 255] in '" + path + "'");
  }

  const size_t pixel_count = static_cast<size_t>(width) * static_cast<size_t>(height);
  if (pixel_count / static_cast<size_t>(width) != static_cast<size_t>(height)) {
    throw std::runtime_error("[StaticPriorCostmap] PGM dimensions overflow pixel count in '" + path + "'");
  }

  std::vector<uint8_t> pixels(pixel_count, 0u);
  auto normalize = [max_value](int value) -> uint8_t {
    return static_cast<uint8_t>(
      std::lround(static_cast<double>(value) * 255.0 / static_cast<double>(max_value)));
  };

  if (magic == "P5") {
    const int separator = input.get();
    if (separator == std::char_traits<char>::eof() || !std::isspace(static_cast<unsigned char>(separator))) {
      throw std::runtime_error("[StaticPriorCostmap] missing PGM raster separator in '" + path + "'");
    }
    if (separator == '\r' && input.peek() == '\n') {
      input.get();
    }
    std::vector<unsigned char> raw(pixel_count, 0u);
    input.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(pixel_count));
    if (input.gcount() != static_cast<std::streamsize>(pixel_count)) {
      throw std::runtime_error(
        "[StaticPriorCostmap] PGM pixel count is smaller than declared in '" + path + "'");
    }
    for (size_t i = 0; i < pixel_count; ++i) {
      if (raw[i] > max_value) {
        throw std::runtime_error(
          "[StaticPriorCostmap] PGM pixel exceeds maximum gray value in '" + path + "'");
      }
      pixels[i] = normalize(raw[i]);
    }
  } else {
    for (size_t i = 0; i < pixel_count; ++i) {
      const int value = parsePgmInt(readPgmToken(input), "pixel", path);
      if (value < 0 || value > max_value) {
        throw std::runtime_error(
          "[StaticPriorCostmap] PGM pixel is outside declared gray range in '" + path + "'");
      }
      pixels[i] = normalize(value);
    }
  }
  if (magic == "P5" ? input.peek() != std::char_traits<char>::eof() : !readPgmToken(input).empty()) {
    throw std::runtime_error("[StaticPriorCostmap] extra pixels in '" + path + "'");
  }
  return pixels;
}

double requireFiniteYamlScalar(const YAML::Node & root, const char * key, const std::string & path)
{
  if (!root[key] || !root[key].IsScalar()) {
    throw std::runtime_error(
      "[StaticPriorCostmap] required YAML scalar '" + std::string(key) + "' is missing in '" + path + "'");
  }
  const double value = root[key].as<double>();
  if (!std::isfinite(value)) {
    throw std::runtime_error(
      "[StaticPriorCostmap] YAML scalar '" + std::string(key) + "' must be finite in '" + path + "'");
  }
  return value;
}

// Felzenszwalb-Huttenlocher exact 1D squared Euclidean distance transform.
void distanceTransform1D(const std::vector<double> & f,
  size_t n,
  std::vector<int> & v,
  std::vector<double> & z,
  std::vector<double> & out)
{
  int k = -1;
  for (size_t q = 0; q < n; ++q) {
    if (f[q] >= kDistanceInf * 0.5) {
      continue;
    }
    if (k < 0) {
      k = 0;
      v[0] = static_cast<int>(q);
      z[0] = -std::numeric_limits<double>::infinity();
      z[1] = std::numeric_limits<double>::infinity();
      continue;
    }

    const double qd = static_cast<double>(q);
    double s = 0.0;
    while (k >= 0) {
      const int vk = v[k];
      const double vkd = static_cast<double>(vk);
      s = ((f[q] + qd * qd) - (f[static_cast<size_t>(vk)] + vkd * vkd)) / (2.0 * (qd - vkd));
      if (s <= z[k]) {
        --k;
      } else {
        break;
      }
    }
    ++k;
    v[k] = static_cast<int>(q);
    z[k] = (k == 0) ? -std::numeric_limits<double>::infinity() : s;
    z[k + 1] = std::numeric_limits<double>::infinity();
  }

  if (k < 0) {
    std::fill_n(out.begin(), n, kDistanceInf);
    return;
  }

  int idx = 0;
  for (size_t q = 0; q < n; ++q) {
    const double qd = static_cast<double>(q);
    while (z[idx + 1] < qd) {
      ++idx;
    }
    const double diff = qd - static_cast<double>(v[idx]);
    out[q] = diff * diff + f[static_cast<size_t>(v[idx])];
  }
}

bool isLethalOrInscribed(uint8_t cost)
{
  return cost == cost_values::LETHAL_OBSTACLE || cost == cost_values::INSCRIBED_INFLATED_OBSTACLE;
}

}  // namespace

StaticPriorCostmap::StaticPriorCostmap(unsigned int size_x,
  unsigned int size_y,
  double resolution,
  double origin_x,
  double origin_y,
  uint8_t default_value,
  double origin_yaw)
: size_x_(size_x), size_y_(size_y), resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y),
  origin_yaw_(origin_yaw), cos_origin_yaw_(std::cos(origin_yaw)), sin_origin_yaw_(std::sin(origin_yaw)),
  has_origin_yaw_(std::abs(origin_yaw) > 1.0e-9)
{
  const size_t count = static_cast<size_t>(size_x_) * static_cast<size_t>(size_y_);
  costs_.assign(count, default_value);
  int8_t raw = 0;
  if (default_value == cost_values::LETHAL_OBSTACLE) {
    raw = 100;
  } else if (default_value == cost_values::NO_INFORMATION) {
    raw = -1;
  }
  raw_occupancy_.assign(count, raw);
}

std::shared_ptr<StaticPriorCostmap> StaticPriorCostmap::loadFromYaml(const std::string & yaml_path,
  double inscribed_radius,
  double inflation_radius,
  double cost_scaling_factor,
  bool track_unknown_space,
  const std::string & pgm_path)
{
  if (yaml_path.empty()) {
    throw std::runtime_error("[StaticPriorCostmap] yaml_path must not be empty");
  }

  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const YAML::Exception & error) {
    throw std::runtime_error("[StaticPriorCostmap] failed to load YAML '" + yaml_path + "': " + error.what());
  }

  const double resolution = requireFiniteYamlScalar(root, "resolution", yaml_path);
  const double occupied_thresh = requireFiniteYamlScalar(root, "occupied_thresh", yaml_path);
  const double free_thresh = requireFiniteYamlScalar(root, "free_thresh", yaml_path);
  if (!(0.0 <= free_thresh && free_thresh < occupied_thresh && occupied_thresh <= 1.0)) {
    throw std::runtime_error("[StaticPriorCostmap] invalid occupancy thresholds in '" + yaml_path + "'");
  }
  if (resolution <= 0.0) {
    throw std::runtime_error("[StaticPriorCostmap] YAML resolution must be positive in '" + yaml_path + "'");
  }
  if (!root["origin"] || !root["origin"].IsSequence() || root["origin"].size() != 3u) {
    throw std::runtime_error("[StaticPriorCostmap] YAML 'origin' must have 3 elements in '" + yaml_path + "'");
  }
  const double origin_x = root["origin"][0].as<double>();
  const double origin_y = root["origin"][1].as<double>();
  const double origin_yaw = root["origin"][2].as<double>();
  if (!std::isfinite(origin_x) || !std::isfinite(origin_y) || !std::isfinite(origin_yaw)) {
    throw std::runtime_error("[StaticPriorCostmap] YAML 'origin' values must be finite in '" + yaml_path + "'");
  }

  const int negate = root["negate"] ? root["negate"].as<int>() : 0;
  if (negate != 0 && negate != 1) {
    throw std::runtime_error("[StaticPriorCostmap] negate must be 0 or 1 in '" + yaml_path + "'");
  }

  std::filesystem::path image_path;
  if (!pgm_path.empty()) {
    image_path = pgm_path;
  } else {
    if (!root["image"] || !root["image"].IsScalar()) {
      throw std::runtime_error("[StaticPriorCostmap] YAML 'image' is missing in '" + yaml_path + "'");
    }
    image_path = root["image"].as<std::string>();
    if (image_path.is_relative()) {
      image_path = std::filesystem::path(yaml_path).parent_path() / image_path;
    }
  }

  int width = 0;
  int height = 0;
  const std::vector<uint8_t> pixels = loadPgmPixels(image_path.lexically_normal().string(), width, height);

  auto grid = std::make_shared<StaticPriorCostmap>(static_cast<unsigned int>(width),
    static_cast<unsigned int>(height),
    resolution,
    origin_x,
    origin_y,
    cost_values::FREE_SPACE,
    origin_yaw);

  // Flip PGM image rows (top-down) into ROS map rows (bottom-up: my=0 at origin_y).
  for (int my = 0; my < height; ++my) {
    const int image_row = height - 1 - my;
    const size_t img_row_offset = static_cast<size_t>(image_row) * static_cast<size_t>(width);
    const size_t map_row_offset = static_cast<size_t>(my) * static_cast<size_t>(width);
    for (int mx = 0; mx < width; ++mx) {
      const double gray = static_cast<double>(pixels[img_row_offset + static_cast<size_t>(mx)]);
      const double occ = negate ? gray / 255.0 : (255.0 - gray) / 255.0;
      const size_t map_idx = map_row_offset + static_cast<size_t>(mx);
      if (occ > occupied_thresh) {
        grid->raw_occupancy_[map_idx] = 100;
        grid->costs_[map_idx] = cost_values::LETHAL_OBSTACLE;
      } else if (occ < free_thresh) {
        grid->raw_occupancy_[map_idx] = 0;
        grid->costs_[map_idx] = cost_values::FREE_SPACE;
      } else {
        grid->raw_occupancy_[map_idx] = -1;
        grid->costs_[map_idx] = track_unknown_space ? cost_values::NO_INFORMATION : cost_values::FREE_SPACE;
      }
    }
  }

  if (inscribed_radius > 0.0 || inflation_radius > 0.0) {
    grid->inflate(inscribed_radius, inflation_radius, cost_scaling_factor, false);
  }
  return grid;
}

void StaticPriorCostmap::setCost(unsigned int mx, unsigned int my, uint8_t cost)
{
  if (!isValid(mx, my)) {
    return;
  }
  const size_t idx = static_cast<size_t>(my) * static_cast<size_t>(size_x_) + static_cast<size_t>(mx);
  costs_[idx] = cost;
  if (cost == cost_values::LETHAL_OBSTACLE) {
    raw_occupancy_[idx] = 100;
  } else if (cost == cost_values::NO_INFORMATION) {
    raw_occupancy_[idx] = -1;
  } else {
    raw_occupancy_[idx] = 0;
  }
}

uint8_t StaticPriorCostmap::getCost(unsigned int mx, unsigned int my) const
{
  return value(mx, my);
}

void StaticPriorCostmap::inflate(
  double inscribed_radius, double inflation_radius, double cost_scaling_factor, bool inflate_unknown)
{
  if (size_x_ == 0u || size_y_ == 0u || resolution_ <= 0.0) {
    return;
  }
  inscribed_radius = std::max(0.0, inscribed_radius);
  inflation_radius = std::max(inscribed_radius, inflation_radius);
  cost_scaling_factor = std::max(0.0, cost_scaling_factor);

  const size_t w = size_x_;
  const size_t h = size_y_;
  const size_t total = w * h;

  std::vector<double> tmp(total, kDistanceInf);
  const size_t max_dim = std::max(w, h);
  std::vector<double> f(max_dim, kDistanceInf);
  std::vector<double> d(max_dim, kDistanceInf);
  std::vector<int> v(max_dim, 0);
  std::vector<double> z(max_dim + 1u, 0.0);

  // Pass 1: horizontal 1D squared distance transform per row.
  for (size_t y = 0; y < h; ++y) {
    const size_t row = y * w;
    for (size_t x = 0; x < w; ++x) {
      f[x] = (costs_[row + x] == cost_values::LETHAL_OBSTACLE) ? 0.0 : kDistanceInf;
    }
    distanceTransform1D(f, w, v, z, d);
    for (size_t x = 0; x < w; ++x) {
      tmp[row + x] = d[x];
    }
  }

  // Pass 2: vertical 1D squared distance transform per column -> exact 2D squared distance.
  const double max_radius_cells_sq =
    (inflation_radius / resolution_) * (inflation_radius / resolution_) + 1.0e-6;
  for (size_t x = 0; x < w; ++x) {
    for (size_t y = 0; y < h; ++y) {
      f[y] = tmp[y * w + x];
    }
    distanceTransform1D(f, h, v, z, d);
    for (size_t y = 0; y < h; ++y) {
      const size_t idx = y * w + x;
      const uint8_t current = costs_[idx];
      if (current == cost_values::LETHAL_OBSTACLE) {
        continue;
      }
      if (current == cost_values::NO_INFORMATION && !inflate_unknown) {
        continue;
      }
      const double dist_sq_cells = d[y];
      if (dist_sq_cells > max_radius_cells_sq || dist_sq_cells >= kDistanceInf * 0.5) {
        continue;
      }
      const double dist_m = std::sqrt(dist_sq_cells) * resolution_;
      uint8_t inflated = cost_values::FREE_SPACE;
      if (dist_m <= inscribed_radius) {
        inflated = cost_values::INSCRIBED_INFLATED_OBSTACLE;
      } else if (dist_m <= inflation_radius) {
        const double factor = std::exp(-cost_scaling_factor * (dist_m - inscribed_radius));
        const double scaled = std::round((static_cast<double>(cost_values::INSCRIBED_INFLATED_OBSTACLE) - 1.0) * factor);
        inflated = static_cast<uint8_t>(std::clamp(scaled, 1.0, 252.0));
      }
      if (current == cost_values::NO_INFORMATION) {
        costs_[idx] = inflated;
      } else {
        costs_[idx] = std::max(current, inflated);
      }
    }
  }
}

nav_msgs::msg::OccupancyGrid StaticPriorCostmap::toRawOccupancyGrid(
  const builtin_interfaces::msg::Time & stamp, const std::string & frame_id) const
{
  nav_msgs::msg::OccupancyGrid msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.info.map_load_time = stamp;
  msg.info.resolution = static_cast<float>(resolution_);
  msg.info.width = size_x_;
  msg.info.height = size_y_;
  msg.info.origin.position.x = origin_x_;
  msg.info.origin.position.y = origin_y_;
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.z = std::sin(origin_yaw_ * 0.5);
  msg.info.origin.orientation.w = std::cos(origin_yaw_ * 0.5);
  msg.data = raw_occupancy_;
  return msg;
}

nav_msgs::msg::OccupancyGrid StaticPriorCostmap::toInflatedOccupancyGrid(
  const builtin_interfaces::msg::Time & stamp, const std::string & frame_id) const
{
  nav_msgs::msg::OccupancyGrid msg = toRawOccupancyGrid(stamp, frame_id);
  msg.data.resize(costs_.size());
  for (size_t i = 0; i < costs_.size(); ++i) {
    const uint8_t c = costs_[i];
    if (c == cost_values::NO_INFORMATION) {
      msg.data[i] = -1;
    } else if (c == cost_values::LETHAL_OBSTACLE) {
      msg.data[i] = 100;
    } else if (c == cost_values::INSCRIBED_INFLATED_OBSTACLE) {
      msg.data[i] = 99;
    } else if (c == cost_values::FREE_SPACE) {
      msg.data[i] = 0;
    } else {
      msg.data[i] = static_cast<int8_t>(std::clamp(static_cast<int>(std::lround(1.0 + 97.0 * (c - 1.0) / 251.0)), 1, 98));
    }
  }
  return msg;
}

bool StaticPriorCostmap::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  if (size_x_ == 0u || size_y_ == 0u || resolution_ <= 0.0 || !std::isfinite(wx) || !std::isfinite(wy)) {
    return false;
  }
  double lx = wx - origin_x_;
  double ly = wy - origin_y_;
  if (has_origin_yaw_) {
    const double dx = lx;
    const double dy = ly;
    lx = cos_origin_yaw_ * dx + sin_origin_yaw_ * dy;
    ly = -sin_origin_yaw_ * dx + cos_origin_yaw_ * dy;
  }
  if (lx < 0.0 || ly < 0.0) {
    return false;
  }
  const double gx = std::floor(lx / resolution_);
  const double gy = std::floor(ly / resolution_);
  if (gx < 0.0 || gy < 0.0 || gx >= static_cast<double>(size_x_) || gy >= static_cast<double>(size_y_)) {
    return false;
  }
  mx = static_cast<unsigned int>(gx);
  my = static_cast<unsigned int>(gy);
  return true;
}

void StaticPriorCostmap::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  const double lx = (static_cast<double>(mx) + 0.5) * resolution_;
  const double ly = (static_cast<double>(my) + 0.5) * resolution_;
  if (has_origin_yaw_) {
    wx = origin_x_ + cos_origin_yaw_ * lx - sin_origin_yaw_ * ly;
    wy = origin_y_ + sin_origin_yaw_ * lx + cos_origin_yaw_ * ly;
  } else {
    wx = origin_x_ + lx;
    wy = origin_y_ + ly;
  }
}

uint8_t StaticPriorCostmap::value(unsigned int mx, unsigned int my) const
{
  if (!isValid(mx, my)) {
    return cost_values::LETHAL_OBSTACLE;
  }
  return costs_[static_cast<size_t>(my) * static_cast<size_t>(size_x_) + static_cast<size_t>(mx)];
}

const unsigned char * StaticPriorCostmap::values() const
{
  return costs_.empty() ? nullptr : costs_.data();
}

bool StaticPriorCostmap::copyValues(std::vector<unsigned char> & out) const
{
  if (costs_.empty()) {
    out.clear();
    return false;
  }
  out = costs_;
  return true;
}

bool StaticPriorCostmap::isValid(unsigned int mx, unsigned int my) const
{
  return mx < size_x_ && my < size_y_;
}

bool StaticPriorCostmap::isFree(unsigned int mx, unsigned int my) const
{
  if (!isValid(mx, my)) {
    return false;
  }
  const uint8_t cost = value(mx, my);
  return cost != cost_values::NO_INFORMATION && cost < cost_values::INSCRIBED_INFLATED_OBSTACLE;
}

rog_map::QueryResult StaticPriorCostmap::query(const Eigen::Vector3d & pos) const
{
  rog_map::QueryResult result;
  if (!pos.allFinite()) {
    result.status = rog_map::QueryStatus::NONFINITE_INPUT;
    return result;
  }
  unsigned int mx = 0u;
  unsigned int my = 0u;
  if (!worldToMap(pos.x(), pos.y(), mx, my)) {
    result.status = rog_map::QueryStatus::OUT_OF_MAP;
    return result;
  }
  const uint8_t cost = value(mx, my);
  result.ok = true;
  result.status = rog_map::QueryStatus::OK;
  result.distance = isLethalOrInscribed(cost) ? -1.0 : resolution_;
  result.gradient = Eigen::Vector3d::Zero();
  return result;
}

bool StaticPriorCostmap::evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const
{
  const auto result = query(pos);
  dist = result.distance;
  grad = result.gradient;
  return result.ok;
}

}  // namespace minco_planner
