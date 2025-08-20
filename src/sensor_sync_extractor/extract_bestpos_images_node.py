#!/usr/bin/env python3
import os
import math
import pathlib
import time
from collections import deque
from typing import Dict, List, Tuple, Optional

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time as RosTime

from sensor_msgs.msg import CompressedImage

# Import NovAtel BESTPOS
from novatel_oem7_msgs.msg import BESTPOS

from rclpy.qos import qos_profile_sensor_data

def ros_time_to_sec(t: RosTime) -> float:
    return float(t.sec) + float(t.nanosec) * 1e-9

class BestposImageJoiner(Node):
    def __init__(self):
        super().__init__('bestpos_image_joiner')

        # Parameters
        self.declare_parameter('output_dir', str(pathlib.Path.cwd()))
        self.declare_parameter('image_topic', '/zed/zed_node/left_raw/image_raw_color/compressed')
        self.declare_parameter('bestpos_topic', '/novatel/oem7/bestpos')
        self.declare_parameter('pair_window_sec', 0.05)   # +/- 50 ms
        self.declare_parameter('image_format', 'jpg')     # 'jpg' or 'png'
        self.declare_parameter('max_image_buffer', 1000)  # number of images to buffer
        self.declare_parameter('use_wall_clock', False)   # for debugging without /clock
        self.declare_parameter('save_all_images', False)  # save even if not paired yet

        self.output_dir: str = self.get_parameter('output_dir').get_parameter_value().string_value
        self.image_topic: str = self.get_parameter('image_topic').get_parameter_value().string_value
        self.bestpos_topic: str = self.get_parameter('bestpos_topic').get_parameter_value().string_value
        self.pair_window_sec: float = self.get_parameter('pair_window_sec').get_parameter_value().double_value
        self.image_format: str = self.get_parameter('image_format').get_parameter_value().string_value.lower()
        self.max_image_buffer: int = self.get_parameter('max_image_buffer').get_parameter_value().integer_value
        self.use_wall_clock: bool = self.get_parameter('use_wall_clock').get_parameter_value().bool_value
        self.save_all_images: bool = self.get_parameter('save_all_images').get_parameter_value().bool_value

        assert self.image_format in ('jpg', 'jpeg', 'png'), "image_format must be 'jpg' or 'png'"

        # Output dirs
        self.images_dir = os.path.join(self.output_dir, 'images')
        self.meta_dir   = os.path.join(self.output_dir, 'meta')
        os.makedirs(self.images_dir, exist_ok=True)
        os.makedirs(self.meta_dir, exist_ok=True)

        # Index table path
        self.index_path = os.path.join(self.meta_dir, 'bestpos_image_index.tsv')
        if not os.path.exists(self.index_path):
            with open(self.index_path, 'w') as f:
                f.write("timestamp\tlongitude\tlatitude\timage\timage_timestamp_diff\n")

        # Image buffer: store (t, msg, saved_path or None)
        self.image_buffer: deque = deque()

        # Subscriptions
        self._sub_img = self.create_subscription(
            CompressedImage,
            self.image_topic,
            self.image_cb,
            qos_profile_sensor_data,
        )

        self._sub_bestpos = self.create_subscription(
            BESTPOS,
            self.bestpos_topic,
            self.bestpos_cb,
            qos_profile_sensor_data,
        )

        self.get_logger().info(f"BestposImageJoiner started. Pairing {self.bestpos_topic} with {self.image_topic}")
        self.get_logger().info(f"Saving to: {self.output_dir}")

    def now_sec(self) -> float:
        if self.use_wall_clock:
            return time.time()
        else:
            n = self.get_clock().now().to_msg()
            return ros_time_to_sec(n)

    def image_cb(self, msg: CompressedImage):
        t = ros_time_to_sec(msg.header.stamp)

        # Optionally save every image immediately (unique filename)
        saved_path = None
        if self.save_all_images:
            saved_path = self.save_image_bytes(msg.data, t)

        # Buffer the message (limit size)
        self.image_buffer.append((t, msg, saved_path))
        while len(self.image_buffer) > self.max_image_buffer:
            self.image_buffer.popleft()

    def bestpos_cb(self, msg: BESTPOS):
        t_best = ros_time_to_sec(msg.header.stamp)

        # Find nearest image in buffer within window
        t_img, img_msg, saved_path = self.find_nearest_image(t_best, self.pair_window_sec)

        if img_msg is None:
            # No image within window; skip writing a row (or write empty path if desired)
            return

        # Save image if not already saved
        if saved_path is None:
            saved_path = self.save_image_bytes(img_msg.data, t_img)

        # Compute absolute diff in ms
        diff_ms = abs(t_img - t_best) * 1000.0

        # Write row to index
        with open(self.index_path, 'a') as f:
            f.write(f"{t_best:.9f}\t{msg.lon:.12f}\t{msg.lat:.12f}\t{saved_path}\t{diff_ms:.3f}\n")

    def save_image_bytes(self, data: bytes, stamp_sec: float) -> str:
        ts_int = int(round(stamp_sec * 1e9))
        img_path = os.path.join(self.images_dir, f"{ts_int}.{self.image_format}")
        # Only write if it doesn't exist (avoid duplicates)
        if not os.path.exists(img_path):
            with open(img_path, "wb") as f:
                f.write(data)
        return img_path

    def find_nearest_image(self, t: float, window: float) -> Tuple[float, Optional[CompressedImage], Optional[str]]:
        if not self.image_buffer:
            return (0.0, None, None)
        best_dt = float('inf')
        best = None
        best_t = 0.0
        best_path = None
        # Search from most recent backwards
        for ti, imsg, path in reversed(self.image_buffer):
            dt = abs(ti - t)
            if dt < best_dt:
                best_dt = dt
                best = imsg
                best_t = ti
                best_path = path
            else:
                # optional heuristic: break if dt increases
                pass
        if best is not None and best_dt <= window:
            return (best_t, best, best_path)
        return (0.0, None, None)

def main():
    rclpy.init()
    node = BestposImageJoiner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


