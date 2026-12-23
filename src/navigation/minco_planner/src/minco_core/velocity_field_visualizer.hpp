// Keep only the latest planning snapshot. The ROS timer owns sampling and serialization.
#pragma once
#include "minco_core/components/dynamic_guard.hpp"
#include "minco_core/components/velocity_field.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rog_map/query_adapter.hpp>
#include <sstream>
#include <visualization_msgs/msg/marker_array.hpp>

namespace minco_planner {
class VelocityFieldVisualizer
{
  using Marker = visualization_msgs::msg::Marker;
  using Array = visualization_msgs::msg::MarkerArray;
  struct Frame
  {
    std::shared_ptr<const GuardView> observation;
    std::shared_ptr<const rog_map::MapQueryInterface> query;
    std::shared_ptr<const rog_map::MapSnapshot> field;
    double now;
  };
  struct Buffer
  {
    std::shared_ptr<Frame> latest;
    rclcpp_lifecycle::LifecyclePublisher<Array>::SharedPtr publisher;
  };
  std::shared_ptr<Buffer> buffer_;
  rclcpp::TimerBase::SharedPtr timer_;

  static void publish(const Frame & frame, Buffer & out)
  {
    Array array;
    Marker marker;
    marker.header.frame_id = "map";
    marker.action = Marker::DELETEALL;
    array.markers.push_back(marker);
    marker.action = Marker::ADD;
    marker.lifetime = rclcpp::Duration::from_seconds(1.0);
    marker.pose.orientation.w = 1.;
    if (frame.observation && frame.observation->snapshot.valid) {
      const auto & scan = frame.observation->snapshot;
      marker.header.frame_id = scan.frame;
      marker.header.stamp = rclcpp::Time(static_cast<int64_t>(frame.now * 1e9));
      for (const auto & track : scan.tracks) {
        const double age = frame.now - track.hitStamp;
        if (age < 0 || age > track.coastTime() || !track.position.allFinite() || !track.size.allFinite() ||
            !track.velocity.allFinite())
          continue;
        Marker box = marker;
        box.id = track.id;
        box.ns = "tracks";
        box.type = Marker::CUBE;
        box.pose.position.x = track.position.x();
        box.pose.position.y = track.position.y();
        box.pose.position.z = track.position.z();
        box.pose.orientation.x = track.orientation.x();
        box.pose.orientation.y = track.orientation.y();
        box.pose.orientation.z = track.orientation.z();
        box.pose.orientation.w = track.orientation.w();
        box.scale.x = std::max(.01, track.size.x());
        box.scale.y = std::max(.01, track.size.y());
        box.scale.z = std::max(.01, track.size.z());
        box.color.r = 1.;
        box.color.g = track.confirmed ? .08 : .72;
        box.color.a = .55;
        array.markers.push_back(box);
        Marker text = marker;
        text.ns = "speeds";
        text.id = track.id;
        text.type = Marker::TEXT_VIEW_FACING;
        text.pose.position = box.pose.position;
        text.pose.position.z += .5 * box.scale.z + .23;
        text.color.r = text.color.g = text.color.b = text.color.a = 1.;
        text.scale.z = .16;
        std::ostringstream label;
        label << "#" << track.id << " " << std::fixed << std::setprecision(2) << track.velocity.norm()
              << " m/s";
        text.text = label.str();
        array.markers.push_back(text);
        if (track.velocity.norm() < .01)
          continue;
        Marker arrow = marker;
        arrow.ns = "velocity";
        arrow.id = track.id;
        arrow.type = Marker::ARROW;
        arrow.scale.x = .035;
        arrow.scale.y = .095;
        arrow.scale.z = .10;
        arrow.color.r = arrow.color.g = arrow.color.a = 1.;
        auto p = box.pose.position;
        p.z += .5 * box.scale.z + .05;
        arrow.points.push_back(p);
        p.x += track.velocity.x();
        p.y += track.velocity.y();
        arrow.points.push_back(p);
        array.markers.push_back(arrow);
      }
      auto query = std::dynamic_pointer_cast<const VelocityMapQuery>(frame.query);
      if (query && frame.field) {
        const auto & grid = *frame.field;
        std::vector<float> delta;
        query->sampleVelocityDeltaGrid(grid, delta);
        marker.ns = "velocity_delta";
        marker.type = Marker::CUBE_LIST;
        marker.scale.x = marker.scale.y = grid.resolution;
        marker.scale.z = .015;
        marker.color.a = .82;
        for (size_t i = 0; i < delta.size(); ++i) {
          if (delta[i] < .003f)
            continue;
          geometry_msgs::msg::Point p;
          p.x = grid.origin_x + (i % grid.width + .5) * grid.resolution;
          p.y = grid.origin_y + (i / grid.width + .5) * grid.resolution;
          p.z = .18;
          marker.points.push_back(p);
          const float u = std::min(delta[i] / .65f, 1.f);
          std_msgs::msg::ColorRGBA color;
          color.r = std::clamp(2 * u - .25f, 0.f, 1.f);
          color.g = std::clamp(1.5f - std::abs(3 * u - 1.5f), 0.f, 1.f);
          color.b = std::clamp(1.5f - 2 * u, 0.f, 1.f);
          color.a = .82;
          marker.colors.push_back(color);
        }
        if (!marker.points.empty())
          array.markers.push_back(std::move(marker));
      }
    }
    out.publisher->publish(array);
  }

public:
  explicit VelocityFieldVisualizer(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & parameter)
  {
    if (!node || !node->get_parameter_or(parameter, false))
      return;
    buffer_ = std::make_shared<Buffer>();
    buffer_->publisher = node->create_publisher<Array>("/sentry/convoy/plan", 1);
    buffer_->publisher->on_activate();
    timer_ = node->create_wall_timer(std::chrono::milliseconds(80), [buffer = buffer_] {
      auto frame = std::atomic_exchange(&buffer->latest, std::shared_ptr<Frame>{});
      if (frame)
        publish(*frame, *buffer);
    });
  }
  void submit(std::shared_ptr<const GuardView> obs,
    std::shared_ptr<const rog_map::MapQueryInterface> query,
    std::shared_ptr<const rog_map::MapSnapshot> field,
    double now)
  {
    if (buffer_ && buffer_->publisher->get_subscription_count())
      std::atomic_store(&buffer_->latest,
        std::make_shared<Frame>(Frame{std::move(obs), std::move(query), std::move(field), now}));
  }
};
}  // namespace minco_planner
