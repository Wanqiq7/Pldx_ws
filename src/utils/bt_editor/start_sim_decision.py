import os
import sys
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from ros_interfaces.action import NavigateToPose


def main():
    executable = Path(sys.argv[1])
    if not executable.is_file():
        sys.exit(f'bt_manager executable not found: {executable}')
    print('Waiting for the simulation NavigateToPose server before starting bt_manager...', flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node('bt_monitor_sim_readiness')
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    try:
        ready = client.wait_for_server(timeout_sec=120)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if not ready:
        sys.exit('Simulation NavigateToPose is not ready; bt_manager was not started.')
    os.execv(executable, [str(executable), '--ros-args', '-p', 'use_sim_time:=true', *sys.argv[2:]])


if __name__ == '__main__':
    main()
