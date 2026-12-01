#!/usr/bin/env python3
"""Checks that the simulated lidar sees the office room where the world file puts it:

    ros2 launch rosmaster_r2_sim sim.launch.py headless:=true world:=office_room [yaw:=3.14159]
    ros2 run rosmaster_r2_sim office_room_check.py

The expected scan is ray-cast through the boxes of worlds/office_room.sdf that reach the
lidar's height: walls, the sofa, and the table and chair legs (the lidar passes under the
tabletops and seats). Run it once facing each way (yaw 0, then yaw pi) to see the whole room.
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from phase3_check import ray_box
from scan_compare import classify_beam
from world_boxes import load_boxes

LEGGED = ('table_left', 'table_right', 'chair_left', 'chair_right')


def first_hit(boxes, ox, oy, angle):
    """(distance, box) of the nearest box along the ray, or (inf, None)."""
    dx, dy = math.cos(angle), math.sin(angle)
    best = (math.inf, None)
    for b in boxes:
        t = ray_box(ox, oy, dx, dy, b.x0, b.x1, b.y0, b.y1)
        if t < best[0]:
            best = (t, b)
    return best


class OfficeRoomCheck(Node):
    def __init__(self):
        super().__init__('office_room_check', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.latest = {}
        self.create_subscription(LaserScan, '/scan', lambda m: self.latest.__setitem__('/scan', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/odom',
                                 lambda m: self.latest.__setitem__('/ground_truth/odom', m), 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.results = []

    def check(self, name, ok, detail):
        self.results.append(ok)
        self.get_logger().info(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")

    def run(self):
        self.get_logger().info('Waiting for /scan, /ground_truth/odom and TF ...')
        laser = None
        give_up = time.monotonic() + 60.0
        while rclpy.ok() and time.monotonic() < give_up and (laser is None or len(self.latest) < 2):
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                laser = self.tf_buffer.lookup_transform('base_footprint', 'laser', rclpy.time.Time()).transform.translation
            except Exception:  # noqa: BLE001
                pass
        if laser is None or len(self.latest) < 2:
            self.check('topics: all present', False, f'have {sorted(self.latest)}, laser TF {laser is not None}')
            return False

        sdf = os.path.join(get_package_share_directory('rosmaster_r2_sim'), 'worlds', 'office_room.sdf')
        boxes = [b for b in load_boxes(sdf) if b.z0 <= laser.z <= b.z1]
        scan = self.latest['/scan']
        truth = self.latest['/ground_truth/odom'].pose.pose
        yaw = math.atan2(2 * (truth.orientation.w * truth.orientation.z), 1 - 2 * truth.orientation.z ** 2)
        lx = truth.position.x + laser.x * math.cos(yaw) - laser.y * math.sin(yaw)
        ly = truth.position.y + laser.x * math.sin(yaw) + laser.y * math.cos(yaw)
        self.get_logger().info(f'Lidar at ({lx:.2f}, {ly:.2f}) facing {math.degrees(yaw):.0f} deg, '
                               f'{laser.z * 100:.1f} cm up; {len(boxes)} boxes reach that height')

        errors, self_hits, misses = [], 0, 0
        seen = {}           # model -> list of |error| for beams whose expected hit is that model
        for i, measured in enumerate(scan.ranges):
            expected, box = first_hit(boxes, lx, ly, yaw + scan.angle_min + i * scan.angle_increment)
            kind = classify_beam(measured, expected, scan.range_max)
            if kind == 'miss':
                misses += 1
                continue
            if kind == 'self':
                self_hits += 1
                continue
            errors.append(abs(measured - expected))     # inf if nothing was expected there
            if box is not None:
                seen.setdefault(box.model, []).append(abs(measured - expected))
        errors = np.array(errors)
        self.check('scan: matches the room', len(errors) > 0.9 * (len(scan.ranges) - self_hits)
                   and np.median(errors) < 0.03,
                   f'{len(errors)} of {len(scan.ranges)} beams compared, median error {np.median(errors) * 1000:.1f} mm '
                   f'({self_hits} self-hits, {misses} no return)')
        self.check('scan: beams blocked by the robot itself', self_hits < 0.3 * len(scan.ranges),
                   f'{self_hits} of {len(scan.ranges)}')

        for model in LEGGED:
            if model in seen:
                best = min(seen[model])
                self.check(f'scan: sees {model} legs', best < 0.05,
                           f'{len(seen[model])} beams, closest match {best * 1000:.1f} mm')
        if 'door_blocker' in seen:
            err = float(np.median(seen['door_blocker']))
            self.check('scan: sees the doorway', err < 0.05,
                       f'{len(seen["door_blocker"])} beams through the gap, median error {err * 1000:.1f} mm')

        passed = sum(self.results)
        self.get_logger().info(f'{passed}/{len(self.results)} checks passed')
        return passed == len(self.results)


def main():
    rclpy.init()
    node = OfficeRoomCheck()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
