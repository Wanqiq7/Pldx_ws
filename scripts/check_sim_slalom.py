#!/usr/bin/env python3
"""Verify a slalom route against Gazebo ground truth."""

import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from gz.msgs10.contacts_pb2 import Contacts
from gz.transport13 import Node as GazeboNode
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


START = (2.0, 1.0)
WAYPOINT_FILE = (Path(__file__).resolve().parents[1]
                 / "src/navigation/navi2_bringup/maps/slalom/waypoints.csv")
FINISH = (8.0, 7.0)
TURN_GATES = {
    "right_lower": ((7.75, 1.00), (9.20, 1.98), (7.75, 2.87)),
    "left_lower": ((2.30, 2.08), (0.90, 2.98), (2.30, 3.85)),
    "right_upper": ((7.75, 3.60), (9.20, 4.48), (7.75, 5.35)),
    "left_upper": ((2.30, 5.10), (0.90, 5.98), (2.30, 6.85)),
}
GATES = tuple(
    (f"{pole}/{phase}", target)
    for pole, points in TURN_GATES.items()
    for phase, target in zip(("approach", "outside", "return"), points)
)
GATE_RADIUS = 0.40
STOP_SPEED = 0.05
FINISH_RADIUS = 0.20
MAX_INTERMEDIATE_STOP = 0.50
COMMAND_TOPICS = ("/cmd_vel_mpc", "/sim/cmd_vel")
CONTACT_LINKS = (
    "south_wall", "north_wall", "west_wall", "east_wall",
    "right_lower", "left_lower", "right_upper", "left_upper",
)


class SlalomCheck(Node):
    def __init__(self):
        super().__init__("slalom_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.action = ActionClient(self, NavigateThroughPoses, "/navigate_through_poses")
        self.navigator_state = self.create_client(GetState, "/bt_navigator/get_state")
        self.truth_subscription = self.create_subscription(
            Odometry, "/sim/ground_truth/odom", self.record_truth, qos_profile_sensor_data,
        )
        self.command_samples = {topic: 0 for topic in COMMAND_TOPICS}
        self.nonzero_yaw_commands = {topic: 0 for topic in COMMAND_TOPICS}
        self.command_subscriptions = [
            self.create_subscription(
                Twist, topic, lambda message, topic=topic: self.record_command(message, topic), 10,
            )
            for topic in COMMAND_TOPICS
        ]
        self.gazebo = GazeboNode()
        self.contacts = set()
        self.gates = []
        self.trace = []
        self.last_truth = None
        self.max_truth_yaw_rate = 0.0
        self.stop_since = None
        self.stop_duration = 0.0
        self.has_moved = False
        self.intermediate_stop_since = None
        self.longest_intermediate_stop = 0.0
        self.running = False
        self.status = None
        self.goal_handle = None

    def record_command(self, message, topic):
        if self.running:
            self.command_samples[topic] += 1
            if message.angular.z != 0.0:
                self.nonzero_yaw_commands[topic] += 1

    def record_truth(self, message):
        position = message.pose.pose.position
        velocity = message.twist.twist.linear
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        speed = math.hypot(velocity.x, velocity.y)
        point = (position.x, position.y)
        self.last_truth = point
        if not self.running:
            return
        self.max_truth_yaw_rate = max(self.max_truth_yaw_rate, abs(message.twist.twist.angular.z))
        if not self.trace or stamp - self.trace[-1][0] >= 0.05:
            self.trace.append([stamp, *point, speed])
        index = len(self.gates)
        if index < len(GATES):
            name, target = GATES[index]
            if math.dist(point, target) <= GATE_RADIUS:
                self.gates.append({"name": name, "point": point, "speed": speed})
                self.get_logger().info(f"Passed {name} at {speed:.2f} m/s")

        at_finish = math.dist(point, FINISH) <= FINISH_RADIUS
        moving = speed > STOP_SPEED
        self.has_moved |= moving
        if self.has_moved and not at_finish and not moving:
            if self.intermediate_stop_since is None:
                self.intermediate_stop_since = stamp
            self.longest_intermediate_stop = max(
                self.longest_intermediate_stop, stamp - self.intermediate_stop_since,
            )
        else:
            self.intermediate_stop_since = None

        if at_finish and not moving:
            if self.stop_since is None:
                self.stop_since = stamp
            self.stop_duration = stamp - self.stop_since
        else:
            self.stop_since = None
            self.stop_duration = 0.0

    def contact(self, message, link):
        if self.running and message.contact:
            self.contacts.add(link)

    def wait_for(self, condition, deadline, description):
        while not condition():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=0.1)

    def run(self, timeout, observe, waypoints):
        startup = time.monotonic() + 60.0
        topics = {
            link: f"/world/default/model/slalom_course/link/{link}/sensor/contact/contact"
            for link in CONTACT_LINKS
        }
        self.wait_for(
            lambda: self.last_truth is not None and self.action.server_is_ready()
            and self.navigator_state.service_is_ready()
            and set(topics.values()).issubset(self.gazebo.topic_list()),
            startup, "slalom Gazebo scene and navigation server",
        )
        while True:
            state = self.navigator_state.call_async(GetState.Request())
            self.wait_for(state.done, startup, "navigator state response")
            if state.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                break
            retry_at = time.monotonic() + 0.5
            self.wait_for(lambda: time.monotonic() >= retry_at, startup, "navigator activation")
        if math.dist(self.last_truth, START) > 0.25:
            raise RuntimeError("Restart the slalom scene to return the chassis to the start")
        for link, topic in topics.items():
            if not self.gazebo.subscribe(Contacts, topic, lambda message, link=link: self.contact(message, link)):
                raise RuntimeError(f"Could not subscribe to {topic}")

        deadline = time.monotonic() + timeout
        self.running = True
        if observe:
            self.get_logger().info("Ready. Start the route in the Waypoint Editor panel.")
        else:
            self.submit_task(deadline, waypoints)
        self.wait_for(lambda: self.stop_duration >= 2.0,
                      deadline if observe else min(deadline, time.monotonic() + 12.0),
                      "2 seconds stopped within 0.20 m of the finish")
        if self.contacts:
            raise RuntimeError("Gazebo recorded an obstacle contact")
        if len(self.gates) != len(GATES):
            raise RuntimeError(f"Gazebo trace missed {GATES[len(self.gates)][0]}")
        if any(gate["speed"] <= STOP_SPEED for gate in self.gates):
            raise RuntimeError("Gazebo recorded a stopped chassis at an intermediate gate")
        if self.longest_intermediate_stop >= MAX_INTERMEDIATE_STOP:
            raise RuntimeError("Gazebo recorded an intermediate stop lasting at least 0.50 s")
        for topic in COMMAND_TOPICS:
            if not self.command_samples[topic]:
                raise RuntimeError(f"No velocity commands received on {topic}")
            if self.nonzero_yaw_commands[topic]:
                raise RuntimeError(f"Nonzero yaw velocity command received on {topic}")

    def submit_task(self, deadline, waypoints):
        goal = NavigateThroughPoses.Goal()
        for target in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = target
            pose.pose.orientation.w = 1.0
            goal.poses.append(pose)

        accepted = self.action.send_goal_async(goal)
        self.wait_for(accepted.done, deadline, "goal acceptance")
        self.goal_handle = accepted.result()
        if not self.goal_handle.accepted:
            raise RuntimeError("Slalom goal was rejected")
        result = self.goal_handle.get_result_async()
        self.wait_for(result.done, deadline, "slalom action result")
        self.status = result.result().status
        if self.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"Slalom action returned status {self.status}")

    def report(self):
        return {
            "action_status": self.status,
            "gates": self.gates,
            "contacts": sorted(self.contacts),
            "finish_error_m": math.dist(self.last_truth, FINISH) if self.last_truth else None,
            "stop_duration_s": self.stop_duration,
            "longest_intermediate_stop_s": self.longest_intermediate_stop,
            "command_samples": self.command_samples,
            "nonzero_yaw_commands": self.nonzero_yaw_commands,
            "max_truth_yaw_rate_rad_s": self.max_truth_yaw_rate,
            "trace": self.trace,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--observe", action="store_true", help="Observe a task started in RViz")
    parser.add_argument("--waypoints", type=Path, help="Submit this CSV instead of the stock route")
    args = parser.parse_args()
    if args.observe and args.waypoints is not None:
        parser.error("--waypoints cannot be used with --observe")
    waypoints = ()
    if not args.observe:
        waypoint_file = args.waypoints or WAYPOINT_FILE
        try:
            with waypoint_file.open(newline="") as waypoint_stream:
                waypoints = tuple(
                    (float(row["pose_x"]), float(row["pose_y"]))
                    for row in csv.DictReader(waypoint_stream)
                )
        except (OSError, ValueError, KeyError, TypeError, csv.Error) as error:
            parser.error(f"{waypoint_file}: {error}")
        if any(not math.isfinite(value) for point in waypoints for value in point):
            parser.error(f"{waypoint_file} must contain finite coordinates")
        if not waypoints or waypoints[-1] != FINISH:
            parser.error(f"{waypoint_file} must end at the slalom finish {FINISH}")
    rclpy.init()
    checker = SlalomCheck()
    failure = None
    try:
        checker.run(args.timeout, args.observe, waypoints)
    except (RuntimeError, KeyboardInterrupt) as error:
        failure = str(error) or "Interrupted"
        if (checker.goal_handle is not None and checker.goal_handle.accepted
            and checker.status is None and rclpy.ok()):
            cancel = checker.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(checker, cancel, timeout_sec=2.0)
    finally:
        checker.running = False
        report = checker.report()
        report["failure"] = failure
        if args.report is not None:
            args.report.write_text(json.dumps(report, indent=2) + "\n")
        report.pop("trace")
        print(json.dumps(report, indent=2))
        checker.destroy_node()
        rclpy.try_shutdown()
    return int(failure is not None)


if __name__ == "__main__":
    raise SystemExit(main())
