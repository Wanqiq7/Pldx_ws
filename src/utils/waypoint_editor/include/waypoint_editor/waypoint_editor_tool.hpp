#ifndef WAYPOINT_EDITOR__WAYPOINT_EDITOR_TOOL_HPP_
#define WAYPOINT_EDITOR__WAYPOINT_EDITOR_TOOL_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros_interfaces/action/navigate_through_poses.hpp>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/interactive_marker_control.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include <vector>
#include <string>

namespace waypoint_editor
{

struct Waypoint
{
    geometry_msgs::msg::PoseStamped pose;
    std::string function_command;
};

class WaypointEditorTool : public rviz_default_plugins::tools::PoseTool
{
public:
    WaypointEditorTool();
    ~WaypointEditorTool() override;

    void onInitialize() override;
    void load(const rviz_common::Config &config) override;
    void save(rviz_common::Config config) const override;
    void activate() override;
    void deactivate() override;

    void onPoseSet(double x, double y, double theta) override;
    void updateWaypointMarker();
    visualization_msgs::msg::InteractiveMarker createWaypointMarker(int id);
    void processFeedback(const std::shared_ptr<const visualization_msgs::msg::InteractiveMarkerFeedback> &fb);
    void processMenuControl(const std::shared_ptr<const visualization_msgs::msg::InteractiveMarkerFeedback> &fb);
    void handleSaveWaypoints(const std::shared_ptr<std_srvs::srv::Trigger::Request> req, std::shared_ptr<std_srvs::srv::Trigger::Response> res);
    void handleLoadWaypoints(const std::shared_ptr<std_srvs::srv::Trigger::Request> req, std::shared_ptr<std_srvs::srv::Trigger::Response> res);
    void publishLineMarker();
    void publishTotalWpsDist();
    void publishLastWpsDist();

private:
    using NavigateThroughPoses = ros_interfaces::action::NavigateThroughPoses;
    using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateThroughPoses>;
    using Trigger = std_srvs::srv::Trigger;

    struct NavigationState
    {
        void publishStatus(const std::string &text) const;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub;
        GoalHandle::SharedPtr goal;
        bool pending{false};
    };

    void loadWaypointsFile(const QString &path, Trigger::Response &response);
    void startNavigation(Trigger::Response &response);
    void cancelNavigation(Trigger::Response &response);

    rclcpp::Node::SharedPtr nh_;
    std::shared_ptr<interactive_markers::InteractiveMarkerServer> server_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr line_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr total_wp_dist_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr last_wp_dist_pub_;
    rclcpp::TimerBase::SharedPtr line_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr load_service_;
    rclcpp::Service<Trigger>::SharedPtr start_navigation_service_;
    rclcpp::Service<Trigger>::SharedPtr cancel_navigation_service_;
    rclcpp_action::Client<NavigateThroughPoses>::SharedPtr navigation_client_;
    std::shared_ptr<NavigationState> navigation_state_;
    QString waypoint_file_;

    std::vector<Waypoint> waypoints_;
    double total_wp_dist_{0.0};
    double last_wp_dist_{0.0};
};

} // namespace waypoint_editor

#endif // WAYPOINT_EDITOR__WAYPOINT_EDITOR_TOOL_HPP_
