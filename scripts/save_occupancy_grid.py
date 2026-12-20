#!/usr/bin/env python3
"""Standalone ROS 2 OccupancyGrid saver (PGM/PNG/BMP + YAML), independent of Nav2."""

import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def _quaternion_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _cell_to_gray(val: int, mode: str, occ_thresh: float, free_thresh: float) -> int:
    if mode == "raw":
        if val < 0:
            return 205
        return max(0, min(255, int(val)))
    if mode == "scale":
        if val < 0 or val > 100:
            return 205
        return int(round((100.0 - float(val)) * 254.0 / 100.0))
    # Default: trinary
    if val < 0 or val > 100:
        return 205
    occ = float(val) / 100.0
    if occ > occ_thresh:
        return 0
    if occ < free_thresh:
        return 254
    return 205


def write_occupancy_grid(
    msg: OccupancyGrid,
    output_prefix: Path,
    fmt: str,
    mode: str,
    occ_thresh: float,
    free_thresh: float,
) -> tuple[Path, Path]:
    width = int(msg.info.width)
    height = int(msg.info.height)
    if width <= 0 or height <= 0:
        raise ValueError(f"OccupancyGrid has invalid dimensions {width}x{height}")
    if len(msg.data) < width * height:
        raise ValueError(
            f"OccupancyGrid data length {len(msg.data)} < {width}*{height}"
        )

    # Row-flip so image row 0 corresponds to map y = height - 1 (standard ROS map convention).
    pixels = bytearray(width * height)
    data = msg.data
    for img_y in range(height):
        map_y = height - 1 - img_y
        src_row = map_y * width
        dst_row = img_y * width
        for x in range(width):
            pixels[dst_row + x] = _cell_to_gray(
                data[src_row + x], mode, occ_thresh, free_thresh
            )

    fmt_lower = fmt.lower()
    image_path = Path(f"{output_prefix}.{fmt_lower}")
    yaml_path = Path(f"{output_prefix}.yaml")
    image_path.parent.mkdir(parents=True, exist_ok=True)

    if fmt_lower == "pgm":
        header = f"P5\n{width} {height}\n255\n".encode("ascii")
        with image_path.open("wb") as f:
            f.write(header)
            f.write(pixels)
    elif fmt_lower in ("png", "bmp"):
        try:
            from PIL import Image
        except ImportError as exc:
            raise RuntimeError(
                f"Format '{fmt_lower}' requires Pillow (PIL); use --fmt pgm or install pillow."
            ) from exc
        img = Image.frombytes("L", (width, height), bytes(pixels))
        img.save(image_path)
    else:
        raise ValueError(f"Unsupported format '{fmt}' (expected pgm, png, or bmp)")

    yaw = _quaternion_to_yaw(msg.info.origin.orientation)
    yaml_content = (
        f"image: {image_path.name}\n"
        f"mode: {mode}\n"
        f"resolution: {msg.info.resolution}\n"
        f"origin: [{msg.info.origin.position.x}, {msg.info.origin.position.y}, {yaw}]\n"
        f"negate: 0\n"
        f"occupied_thresh: {occ_thresh}\n"
        f"free_thresh: {free_thresh}\n"
    )
    yaml_path.write_text(yaml_content, encoding="utf-8")
    return yaml_path, image_path


class _MapSaverNode(Node):
    def __init__(self, topic: str):
        super().__init__("standalone_map_saver")
        self.received_map: OccupancyGrid | None = None
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        volatile_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._sub_latched = self.create_subscription(
            OccupancyGrid, topic, self._callback, latched_qos
        )
        self._sub_volatile = self.create_subscription(
            OccupancyGrid, topic, self._callback, volatile_qos
        )

    def _callback(self, msg: OccupancyGrid) -> None:
        if self.received_map is None and msg.info.width > 0 and msg.info.height > 0:
            self.received_map = msg


def main() -> int:
    parser = argparse.ArgumentParser(description="Save ROS 2 OccupancyGrid to YAML + image")
    parser.add_argument("-t", "--topic", default="/map", help="OccupancyGrid topic name")
    parser.add_argument("-f", "--output", required=True, help="Output path prefix (without extension)")
    parser.add_argument("--fmt", default="pgm", choices=["pgm", "png", "bmp"], help="Image format")
    parser.add_argument("--mode", default="trinary", choices=["trinary", "scale", "raw"], help="Occupancy encoding mode")
    parser.add_argument("--occ", type=float, default=0.65, help="Occupied probability threshold")
    parser.add_argument("--free", type=float, default=0.25, help="Free probability threshold")
    parser.add_argument("--timeout", type=float, default=10.0, help="Seconds to wait for map message")
    args = parser.parse_args()

    rclpy.init()
    node = _MapSaverNode(args.topic)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and node.received_map is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.received_map is None:
            print(
                f"Error: timed out after {args.timeout:.1f}s waiting for OccupancyGrid on '{args.topic}'.",
                file=sys.stderr,
            )
            return 1
        yaml_path, image_path = write_occupancy_grid(
            node.received_map,
            Path(args.output),
            args.fmt,
            args.mode,
            args.occ,
            args.free,
        )
        print(f"Saved map: {yaml_path} / {image_path}")
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
