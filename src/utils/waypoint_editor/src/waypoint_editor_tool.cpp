#include <rclcpp/rclcpp.hpp>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>
#include <rviz_common/display_context.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/interactive_marker_control.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/menu_entry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/float64.hpp>

#include <QInputDialog>
#include <QLineEdit>
#include <QMessageBox>
#include <QFileDialog>
#include <QFile>
#include <QTextStream>
#include <QStringList>

#include <vector>
#include <string>
#include <cmath>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <array>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "waypoint_editor/waypoint_editor_tool.hpp"

using namespace std::placeholders;

namespace waypoint_editor
{

WaypointEditorTool::WaypointEditorTool() : rviz_default_plugins::tools::PoseTool() {}
WaypointEditorTool::~WaypointEditorTool() {}

void WaypointEditorTool::onInitialize()
{
    PoseTool::onInitialize();

    setName("Add Waypoint");

    nh_ = context_->getRosNodeAbstraction().lock()->get_raw_node();
    server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>(
        "interactive_marker_server",
        nh_,
        rclcpp::SystemDefaultsQoS(),
        rclcpp::SystemDefaultsQoS()
    );
    save_service_ = nh_->create_service<std_srvs::srv::Trigger>(
        "save_waypoints",
        std::bind(&WaypointEditorTool::handleSaveWaypoints, this, _1, _2)
    );
    load_service_ = nh_->create_service<std_srvs::srv::Trigger>(
        "load_waypoints",
        std::bind(&WaypointEditorTool::handleLoadWaypoints, this, _1, _2)
    );

    line_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("waypoint_line", 10);
    total_wp_dist_pub_ = nh_->create_publisher<std_msgs::msg::Float64>("total_wp_dist", 10);
    last_wp_dist_pub_  = nh_->create_publisher<std_msgs::msg::Float64>("last_wp_dist", 10);
    line_timer_ = nh_->create_wall_timer(
        std::chrono::milliseconds(500),
        [this]() {
            publishLineMarker();
            publishTotalWpsDist();
            publishLastWpsDist();
        }
    );

    navigation_client_ = rclcpp_action::create_client<NavigateThroughPoses>(nh_, "navigate_through_poses");
    navigation_state_ = std::make_shared<NavigationState>();
    navigation_state_->status_pub = nh_->create_publisher<std_msgs::msg::String>(
        "waypoint_navigation_status", 10);
    start_navigation_service_ = nh_->create_service<Trigger>(
        "navigate_editor_waypoints",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            startNavigation(*response);
        });
    cancel_navigation_service_ = nh_->create_service<Trigger>(
        "cancel_editor_navigation",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            cancelNavigation(*response);
        });

    waypoints_.clear();
}

void WaypointEditorTool::load(const rviz_common::Config &config)
{
    PoseTool::load(config);
    if (!config.mapGetString("Waypoint File", &waypoint_file_) || waypoint_file_.isEmpty()) {
        return;
    }

    QString path = waypoint_file_;
    const QString prefix = "package://";
    if (path.startsWith(prefix)) {
        const int separator = path.indexOf('/', prefix.size());
        if (separator <= prefix.size()) {
            RCLCPP_ERROR(nh_->get_logger(), "Invalid waypoint package URL: %s", qPrintable(path));
            return;
        }
        try {
            const auto package = path.mid(prefix.size(), separator - prefix.size()).toStdString();
            path = QString::fromStdString(ament_index_cpp::get_package_share_directory(package)) +
                path.mid(separator);
        } catch (const std::exception &error) {
            RCLCPP_ERROR(nh_->get_logger(), "%s", error.what());
            return;
        }
    }

    Trigger::Response response;
    loadWaypointsFile(path, response);
    if (response.success) {
        RCLCPP_INFO(nh_->get_logger(), "%s", response.message.c_str());
    } else {
        RCLCPP_ERROR(nh_->get_logger(), "%s", response.message.c_str());
    }
}

void WaypointEditorTool::save(rviz_common::Config config) const
{
    PoseTool::save(config);
    if (!waypoint_file_.isEmpty()) {
        config.mapSetValue("Waypoint File", waypoint_file_);
    }
}

void WaypointEditorTool::NavigationState::publishStatus(const std::string &text) const
{
    std_msgs::msg::String message;
    message.data = text;
    status_pub->publish(message);
}

void WaypointEditorTool::startNavigation(Trigger::Response &response)
{
    const auto state = navigation_state_;
    if (state->pending || state->goal) {
        response.message = "A waypoint task is already active";
        return;
    }
    if (waypoints_.empty()) {
        response.message = "Add or load waypoints first";
        return;
    }
    if (!navigation_client_->action_server_is_ready()) {
        response.message = "navigate_through_poses server is unavailable";
        return;
    }

    NavigateThroughPoses::Goal request;
    request.poses.reserve(waypoints_.size());
    const auto stamp = nh_->now();
    for (const auto &waypoint : waypoints_) {
        auto pose = waypoint.pose;
        pose.header.stamp = stamp;
        request.poses.push_back(std::move(pose));
    }

    rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions options;
    options.goal_response_callback = [state, count = request.poses.size()](GoalHandle::SharedPtr goal) {
        state->pending = false;
        state->goal = goal;
        state->publishStatus(goal ? "Navigating through " + std::to_string(count) + " waypoints" :
            "Navigation executor rejected the waypoint task");
    };
    options.result_callback = [weak_state = std::weak_ptr<NavigationState>(state)](
        const GoalHandle::WrappedResult &result) {
        const auto state = weak_state.lock();
        if (!state) {
            return;
        }
        state->goal.reset();
        auto status = std::string("Waypoint navigation failed");
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            status = "Waypoint navigation completed";
        } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
            status = "Waypoint navigation canceled";
        } else if (result.result && !result.result->error_msg.empty()) {
            status += ": " + result.result->error_msg;
        }
        state->publishStatus(status);
    };

    state->pending = true;
    try {
        navigation_client_->async_send_goal(request, options);
    } catch (const std::exception &error) {
        state->pending = false;
        response.message = error.what();
        return;
    }
    response.success = true;
}

void WaypointEditorTool::cancelNavigation(Trigger::Response &response)
{
    const auto state = navigation_state_;
    const auto goal = state->goal;
    if (!goal) {
        response.message = state->pending ? "Waiting for navigation executor to accept the task" :
            "No active waypoint task";
        return;
    }
    try {
        navigation_client_->async_cancel_goal(goal, [state, goal](const auto &reply) {
            if (state->goal == goal) {
                state->publishStatus(reply->goals_canceling.empty() ? "Navigation executor rejected cancellation" :
                    "Canceling waypoint navigation");
            }
        });
    } catch (const std::exception &error) {
        response.message = error.what();
        return;
    }
    response.success = true;
}

void WaypointEditorTool::onPoseSet(double x, double y, double theta)
{
    Waypoint wp;
    wp.pose.header.frame_id = "map";
    wp.pose.header.stamp = nh_->now();
    wp.pose.pose.position.x = x;
    wp.pose.pose.position.y = y;
    wp.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, theta);
    wp.pose.pose.orientation.x = 0.0;
    wp.pose.pose.orientation.y = 0.0;
    wp.pose.pose.orientation.z = q.z();
    wp.pose.pose.orientation.w = q.w();

    wp.function_command.clear();

    waypoints_.push_back(std::move(wp));
    
    int new_id = static_cast<int>(waypoints_.size() - 1);
    auto int_marker = createWaypointMarker(new_id);
    server_->insert(int_marker, std::bind(&WaypointEditorTool::processFeedback, this, _1));
    server_->applyChanges();
    RCLCPP_INFO(nh_->get_logger(), "Added waypoint %d", new_id);
    
    if (waypoints_.size() >= 2) {
        const auto &p0 = waypoints_[waypoints_.size()-2].pose.pose.position;
        const auto &p1 = waypoints_.back().pose.pose.position;
        double dx = p1.x - p0.x;
        double dy = p1.y - p0.y;
        last_wp_dist_ = std::hypot(dx, dy);
        total_wp_dist_ += last_wp_dist_;
    }

    deactivate();
}

void WaypointEditorTool::updateWaypointMarker()
{
    server_->clear();
    for (size_t i = 0; i < waypoints_.size(); ++i) {
        auto int_marker = createWaypointMarker(static_cast<int>(i));
        server_->insert(int_marker, std::bind(&WaypointEditorTool::processFeedback, this, _1));
    }

    server_->applyChanges();
}

visualization_msgs::msg::InteractiveMarker WaypointEditorTool::createWaypointMarker(const int id)
{
    const auto & wp = waypoints_[id];

    visualization_msgs::msg::InteractiveMarker int_marker;
    int_marker.header.frame_id = wp.pose.header.frame_id;;
    int_marker.name = std::to_string(id);
    int_marker.description = waypoints_.at(id).function_command;
    int_marker.scale = 1.0;
    int_marker.pose.position = wp.pose.pose.position;
    int_marker.pose.orientation.x = 0.0;
    int_marker.pose.orientation.y = 0.0;
    int_marker.pose.orientation.z = wp.pose.pose.orientation.z;
    int_marker.pose.orientation.w = wp.pose.pose.orientation.w;

    // Position control (sphere)
    visualization_msgs::msg::InteractiveMarkerControl pos_control;
    pos_control.name = "move_position";
    pos_control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_PLANE;
    pos_control.always_visible = true;
    pos_control.orientation.w = 0.7071;
    pos_control.orientation.x = 0.0;
    pos_control.orientation.y = 0.7071;
    pos_control.orientation.z = 0.0;
    {
        visualization_msgs::msg::Marker sphere;
        sphere.type = visualization_msgs::msg::Marker::SPHERE;
        sphere.scale.x = 0.4;
        sphere.scale.y = 0.4;
        sphere.scale.z = 0.4;
        sphere.color.r = 0.0;
        sphere.color.g = 1.0;
        sphere.color.b = 0.0;
        sphere.color.a = 1.0;
        pos_control.markers.push_back(sphere);
    }
    int_marker.controls.push_back(pos_control);

    visualization_msgs::msg::InteractiveMarkerControl rot_control_default;
    rot_control_default.name = "rotate_yaw_default";
    rot_control_default.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
    rot_control_default.orientation.w = 0.7071;
    rot_control_default.orientation.x = 0.0;
    rot_control_default.orientation.y = -0.7071;
    rot_control_default.orientation.z = 0.0;
    rot_control_default.always_visible = true;
    int_marker.controls.push_back(rot_control_default);

    visualization_msgs::msg::InteractiveMarkerControl rot_control_arrow;
    rot_control_arrow.name = "rotate_yaw_arrow";
    rot_control_arrow.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::NONE;
    rot_control_arrow.orientation.w = 0.7071;
    rot_control_arrow.orientation.x = 0.0;
    rot_control_arrow.orientation.y = -0.7071;
    rot_control_arrow.orientation.z = 0.0;
    {
        visualization_msgs::msg::Marker arrow;
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.scale.x = 0.4;
        arrow.scale.y = 0.1;
        arrow.scale.z = 0.1;
        arrow.color.r = 1.0;
        arrow.color.g = 0.0;
        arrow.color.b = 0.0;
        arrow.color.a = 1.0;
        rot_control_arrow.markers.push_back(arrow);
    }
    rot_control_arrow.always_visible = true;
    int_marker.controls.push_back(rot_control_arrow);

    // Text control
    visualization_msgs::msg::InteractiveMarkerControl text_control;
    text_control.name = "display_text";
    text_control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::NONE;
    text_control.always_visible = true;
    {
        visualization_msgs::msg::Marker text;
        text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text.scale.z = 0.2;
        text.color.r = 0.0;
        text.color.g = 0.0;
        text.color.b = 0.0;
        text.color.a = 1.0;
        std::string id_text = "ID:" + std::to_string(id) + "\n" + waypoints_.at(id).function_command;;
        text.text = id_text;
        text.pose.position.x = -0.3;
        text.pose.position.y = -0.3;
        text.pose.position.z = 0.3;
        text_control.markers.push_back(text);
    }
    int_marker.controls.push_back(text_control);

    visualization_msgs::msg::InteractiveMarkerControl menu_control;
    menu_control.name              = "menu";
    menu_control.always_visible    = true;
    menu_control.interaction_mode  = visualization_msgs::msg::InteractiveMarkerControl::MENU;
    int_marker.controls.push_back(menu_control);
    
    visualization_msgs::msg::MenuEntry delete_entry;
    delete_entry.id = 1;
    delete_entry.parent_id = 0;
    delete_entry.title = "Delete Waypoint";
    int_marker.menu_entries.push_back(delete_entry);

    visualization_msgs::msg::MenuEntry change_id_entry;
    change_id_entry.id = 2;
    change_id_entry.parent_id = 0;
    change_id_entry.title = "Change Waypoint ID";
    int_marker.menu_entries.push_back(change_id_entry);
    
    visualization_msgs::msg::MenuEntry add_function_command_entry;
    add_function_command_entry.id = 3;
    add_function_command_entry.parent_id = 0;
    add_function_command_entry.title = "Edit Function Command";
    int_marker.menu_entries.push_back(add_function_command_entry);

    return int_marker;
}

void WaypointEditorTool::processFeedback(const std::shared_ptr<const visualization_msgs::msg::InteractiveMarkerFeedback> &fb)
{
    int id = std::stoi(fb->marker_name);

    switch (fb->event_type)
    {
        case visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE:
        {
            waypoints_[id].pose.pose.position     = fb->pose.position;
            waypoints_[id].pose.pose.orientation.x = 0.0;
            waypoints_[id].pose.pose.orientation.y = 0.0;
            waypoints_[id].pose.pose.orientation.z = fb->pose.orientation.z;
            waypoints_[id].pose.pose.orientation.w = fb->pose.orientation.w;

            server_->setPose(fb->marker_name, fb->pose);
            server_->applyChanges();

            {
                double new_total = 0.0;
                for (size_t i = 1; i < waypoints_.size(); ++i) {
                    const auto &a = waypoints_[i-1].pose.pose.position;
                    const auto &b = waypoints_[i].pose.pose.position;
                    new_total += std::hypot(b.x - a.x, b.y - a.y);
                }
                total_wp_dist_ = new_total;
            }

            {
                double segment = 0.0;
                if (id > 0) {
                    const auto &p0 = waypoints_[id-1].pose.pose.position;
                    const auto &p1 = waypoints_[id].pose.pose.position;
                    segment = std::hypot(p1.x - p0.x, p1.y - p0.y);
                }
                else if (id + 1 < static_cast<int>(waypoints_.size())) {
                    const auto &p0 = waypoints_[id].pose.pose.position;
                    const auto &p1 = waypoints_[id+1].pose.pose.position;
                    segment = std::hypot(p1.x - p0.x, p1.y - p0.y);
                }
                last_wp_dist_ = segment;
            }
            break;
        }

        case visualization_msgs::msg::InteractiveMarkerFeedback::MENU_SELECT:
        {
            processMenuControl(fb);
            break;
        }

        default:
            break;
    }
}

void WaypointEditorTool::processMenuControl(const std::shared_ptr<const visualization_msgs::msg::InteractiveMarkerFeedback> & fb)
{
    if (fb->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::MENU_SELECT) { return; }

    int id = std::stoi(fb->marker_name);
    if (id < 0 || id >= static_cast<int>(waypoints_.size())) { return; }

    switch (fb->menu_entry_id) {
      
        // Delete Waypoint
        case 1:
            waypoints_.erase(waypoints_.begin() + id);
            updateWaypointMarker();
            RCLCPP_INFO(nh_->get_logger(), "Deleted waypoint %d", id);
            break;

        // Change Waypoint ID
        case 2:
        {
         bool ok = false;
            QString current = QString::fromStdString(std::to_string(id));
            QString text = QInputDialog::getText(
                nullptr,
                tr("Change Waypoint ID"),
                tr("Enter New Waypoint ID: %1").arg(id),
                QLineEdit::Normal,
                current,
                &ok
            );

            if (ok) {
                int insert_id = text.toInt();
                if (0 <= insert_id && insert_id < static_cast<int>(waypoints_.size())) {
                    auto tmp_wp = waypoints_[id];
                    waypoints_.erase(waypoints_.begin() + id);
                    waypoints_.insert(waypoints_.begin() + insert_id, tmp_wp);
                    updateWaypointMarker();
                    RCLCPP_INFO(nh_->get_logger(), "Changed waypoint id %d to %d", id, insert_id);
                } else {
                    QMessageBox::warning(
                        nullptr,
                        tr("Invalid Waypoint ID"),
                        tr("Waypoint ID %1 is out of range.\n"
                        "Please enter a value between %2 and %3.")
                        .arg(insert_id)
                        .arg(0)
                        .arg(static_cast<int>(waypoints_.size() - 1))
                    );
                }
            }
        }
            break;

        // Add / Edit Function Command
        case 3:
        {
            bool ok = false;
            QString current = QString::fromStdString(waypoints_[id].function_command);
            QString text = QInputDialog::getText(
                nullptr,
                tr("Edit Function Command"),
                tr("Enter command for waypoint ID: %1").arg(id),
                QLineEdit::Normal,
                current,
                &ok
            );

            if (ok) {
                waypoints_[id].function_command = text.toStdString();
                updateWaypointMarker();
                RCLCPP_INFO(nh_->get_logger(), "Updated command of waypoint %d to '%s'", id, waypoints_[id].function_command.c_str());
            }
        }
            break;

      default:
            break;
    }
}

void WaypointEditorTool::publishLineMarker()
{
    visualization_msgs::msg::Marker line;
    line.header.frame_id = "map";
    line.header.stamp = nh_->now();
    line.ns = "waypoint_lines";
    line.id = 0;
    line.type = visualization_msgs::msg::Marker::LINE_LIST;
    line.action  = visualization_msgs::msg::Marker::ADD;
    line.scale.x = 0.025f;
    line.color.r = 0.0f;
    line.color.g  = 1.0f;
    line.color.b  = 0.0f;
    line.color.a  = 1.0f;

    for (size_t i = 1; i < waypoints_.size(); ++i) {
        geometry_msgs::msg::Point p0 = waypoints_[i-1].pose.pose.position;
        geometry_msgs::msg::Point p1 = waypoints_[i].pose.pose.position;
        line.points.push_back(p0);
        line.points.push_back(p1);
    }

    line_pub_->publish(line);
}

void WaypointEditorTool::publishTotalWpsDist()
{
    std_msgs::msg::Float64 msg;
    msg.data = total_wp_dist_;
    total_wp_dist_pub_->publish(msg);
}

void WaypointEditorTool::publishLastWpsDist()
{
    std_msgs::msg::Float64 msg;
    msg.data = last_wp_dist_;
    last_wp_dist_pub_->publish(msg);
}

void WaypointEditorTool::handleSaveWaypoints(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/, std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
    QString qpath = QFileDialog::getSaveFileName(nullptr, tr("Save Waypoints As"), "", tr("CSV Files (*.csv)"));

    if (qpath.isEmpty()) {
        res->success = false;
        res->message = "Save canceled by user";
        return;
    }

    if (!qpath.endsWith(".csv", Qt::CaseInsensitive)) {
        qpath += ".csv";
    }
    const std::string path = qpath.toStdString();

    std::ofstream ofs(path);
    if (!ofs) {
        QMessageBox::warning(nullptr, tr("Error"), tr("Cannot open file:\n%1").arg(qpath));
        res->success = false;
        res->message = "Failed to open file: " + path;
        return;
    }

    std::vector<std::vector<std::string>> all_cmds;
    all_cmds.reserve(waypoints_.size());
    size_t max_cmds = 0;
    for (const auto & wp : waypoints_) {
        std::vector<std::string> parts;
        std::istringstream ss(wp.function_command);
        std::string token;
        while (std::getline(ss, token, ',')) {
            parts.push_back(token);
        }
        max_cmds = std::max(max_cmds, parts.size());
        all_cmds.push_back(std::move(parts));
    }

    ofs << "id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command";
    for (size_t j = 1; j < max_cmds; ++j) {
        ofs << ",";
    }
    ofs << ",\n";

    for (size_t i = 0; i < waypoints_.size(); ++i) {
        const auto & p = waypoints_[i].pose.pose;
        ofs
          << i << ","
          << p.position.x << "," << p.position.y << "," << p.position.z << ","
          << p.orientation.x << "," << p.orientation.y << ","
          << p.orientation.z << "," << p.orientation.w;

        const auto & parts = all_cmds[i];
        for (size_t j = 0; j < max_cmds; ++j) {
            ofs << ",";
            if (j < parts.size()) {
                ofs << parts[j];
            }
        }
        ofs << ",\n";
    }

    ofs.close();
    res->success = true;
    res->message = "Saved " + std::to_string(waypoints_.size()) + " waypoints to " + path;
    return;
}

void WaypointEditorTool::handleLoadWaypoints(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/, std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
    QString qpath = QFileDialog::getOpenFileName(nullptr, tr("Open Waypoints"), "", tr("CSV Files (*.csv)"));
    if (qpath.isEmpty()) {
        res->success = false;
        res->message = "Load canceled by user";
        return;
    }

    loadWaypointsFile(qpath, *res);
    if (!res->success) {
        QMessageBox::warning(nullptr, tr("Error"), QString::fromStdString(res->message));
    }
}

void WaypointEditorTool::loadWaypointsFile(const QString &path, Trigger::Response &response)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        response.message = "Failed to open file: " + path.toStdString();
        return;
    }

    QTextStream in(&file);
    in.readLine();
    std::vector<Waypoint> loaded;
    std::size_t line_number = 1;

    while (!in.atEnd()) {
        ++line_number;
        QString line = in.readLine().trimmed();
        if (line.isEmpty()) continue;

        QStringList cols = line.split(',');
        if (cols.size() < 9) {
            response.message = "Invalid waypoint at CSV line " + std::to_string(line_number);
            return;
        }

        Waypoint wp;
        wp.pose.header.frame_id = "map";
        wp.pose.header.stamp = nh_->now();
        auto &position = wp.pose.pose.position;
        auto &orientation = wp.pose.pose.orientation;
        const std::array<double *, 7> fields{
            &position.x, &position.y, &position.z,
            &orientation.x, &orientation.y, &orientation.z, &orientation.w};
        int column = 1;
        for (auto *field : fields) {
            bool valid = false;
            *field = cols[column++].toDouble(&valid);
            if (!valid || !std::isfinite(*field)) {
                response.message = "Invalid pose at CSV line " + std::to_string(line_number);
                return;
            }
        }

        QStringList cmdParts = cols.mid(8);
        for (int i = cmdParts.size() - 1; i >= 0; --i) {
            if (cmdParts[i].trimmed().isEmpty()) {
                cmdParts.removeAt(i);
            }
        }

        QString cmd = cmdParts.join(',');
        if (cmd.startsWith('"') && cmd.endsWith('"') && cmd.size() >= 2) {
            cmd = cmd.mid(1, cmd.size() - 2);
        }
        wp.function_command = cmd.toStdString();
        loaded.push_back(std::move(wp));
    }
    if (loaded.empty()) {
        response.message = "No waypoints in " + path.toStdString();
        return;
    }
    waypoints_ = std::move(loaded);

    total_wp_dist_ = 0.0;
    last_wp_dist_  = 0.0;
    const size_t n = waypoints_.size();
    if (n >= 2) {
        for (size_t i = 1; i < n; ++i) {
            const auto &a = waypoints_[i-1].pose.pose.position;
            const auto &b = waypoints_[i].pose.pose.position;
            total_wp_dist_ += std::hypot(b.x - a.x, b.y - a.y);
        }
        const auto &p0 = waypoints_[n-2].pose.pose.position;
        const auto &p1 = waypoints_[n-1].pose.pose.position;
        last_wp_dist_ = std::hypot(p1.x - p0.x, p1.y - p0.y);
    }

    updateWaypointMarker();

    response.success = true;
    response.message = "Loaded " + std::to_string(waypoints_.size()) + " waypoints from " + path.toStdString();
}

void WaypointEditorTool::activate() {}
void WaypointEditorTool::deactivate()
{
    PoseTool::deactivate();
}

} // namespace waypoint_editor

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(waypoint_editor::WaypointEditorTool, rviz_common::Tool)
