#!/usr/bin/env python3
"""Gymnasium environment for the simulated R2: learn to drive around test_room without crashing.

Start the simulator first (no window and no camera makes it much faster):

    ros2 launch rosmaster_r2_sim sim.launch.py world:=test_room headless:=true camera:=false

Then check the environment with random actions:

    ros2 run rosmaster_r2_sim r2_rl_env.py

and train with any Gymnasium-compatible library, for example Stable-Baselines3:

    from r2_rl_env import R2Env
    from stable_baselines3 import PPO
    PPO('MlpPolicy', R2Env()).learn(200_000)

How one step works:
    action -> /cmd_vel (r2_drive.py turns it into steering and wheel speeds)
    wait for the next /scan (10 Hz in sim time, so one step = 0.1 s of simulated driving)
    /scan + /ground_truth/odom -> observation, reward, crashed?
The task (observation, reward, crash rules) lives in r2_rl_core.py.

Reset stops the robot and teleports it to a random free spot with Gazebo's set_pose service.
"""
import math
import random
import subprocess
import threading
import time

import gymnasium as gym
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

import r2_rl_core as core

# Free spots in worlds/test_room.sdf (walls at +-2.05 m, crate at (1.0, 0.5), post at (1.0, -0.6))
START_SPOTS = [(0.0, 0.0), (-1.0, 0.0), (-1.0, 1.0), (-1.0, -1.0), (0.0, 1.2), (0.0, -1.2)]


class R2Env(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, world='test_room', robot='r2', max_steps=500, step_timeout=5.0):
        super().__init__()
        self.world, self.robot = world, robot
        self.max_steps, self.step_timeout = max_steps, step_timeout

        n = core.N_BINS + 2
        low = np.array([0.0] * core.N_BINS + [-1.0, -1.0], dtype=np.float32)
        self.observation_space = gym.spaces.Box(low, np.ones(n, dtype=np.float32), dtype=np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)

        if not rclpy.ok():
            rclpy.init()
        self.node = Node('r2_rl_env', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.node.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, '/ground_truth/odom', self._on_odom, 10)

        self.lock = threading.Lock()
        self.scan, self.scan_count, self.odom = None, 0, None
        # Spin ROS in the background so messages keep arriving while step() waits
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

        self.last_action = np.zeros(2, dtype=np.float32)
        self.steps = 0

    # ----- ROS callbacks -----

    def _on_scan(self, msg):
        with self.lock:
            self.scan = list(msg.ranges)
            self.scan_count += 1

    def _on_odom(self, msg):
        with self.lock:
            self.odom = msg

    # ----- helpers -----

    def _wait_for_scans(self, n=1):
        """Block until n new scans arrive, i.e. n * 0.1 s of simulated time has passed."""
        with self.lock:
            target = self.scan_count + n
        deadline = time.monotonic() + self.step_timeout
        while time.monotonic() < deadline:
            with self.lock:
                if self.scan_count >= target and self.odom is not None:
                    return
            time.sleep(0.001)
        raise TimeoutError('No /scan or /ground_truth/odom from the simulator. Is sim.launch.py '
                           'running (world:=test_room), and is Gazebo unpaused?')

    def _send(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    def _state(self):
        """(observation, closest obstacle, forward speed, x, y) from the latest messages."""
        with self.lock:
            scan, odom = self.scan, self.odom
        bins = core.lidar_bins(scan)
        obs = np.array(bins + list(self.last_action), dtype=np.float32)
        p = odom.pose.pose.position
        return obs, core.min_range(scan), odom.twist.twist.linear.x, p.x, p.y

    def _teleport(self, x, y, yaw):
        """Move the robot with Gazebo's set_pose service (the 'ign' tool that comes with Fortress)."""
        q = (f'name: "{self.robot}", position: {{x: {x}, y: {y}, z: 0.005}}, '
             f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        out = subprocess.run(
            ['ign', 'service', '-s', f'/world/{self.world}/set_pose',
             '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
             '--timeout', '2000', '--req', q],
            capture_output=True, text=True)
        if 'true' not in out.stdout:
            raise RuntimeError(f'set_pose failed: {out.stdout} {out.stderr}')

    # ----- Gymnasium API -----

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        rng = random.Random(seed) if seed is not None else random
        # Stop, wait for r2_drive's acceleration limit to bring the wheels to rest, then teleport
        self._send(0.0, 0.0)
        self._wait_for_scans(6)
        x, y = rng.choice(START_SPOTS)
        self._teleport(x, y, rng.uniform(-math.pi, math.pi))
        self._wait_for_scans(2)           # let the robot settle and fresh data arrive

        self.last_action[:] = 0.0
        self.steps = 0
        obs, *_ = self._state()
        return obs, {}

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        self.last_action = action
        self._send(*core.action_to_cmd(float(action[0]), float(action[1])))
        self._wait_for_scans(1)

        obs, closest, speed, x, y = self._state()
        reward, crashed = core.reward_and_done(speed, closest, x, y)
        self.steps += 1
        truncated = self.steps >= self.max_steps and not crashed
        info = {'closest': closest, 'speed': speed, 'x': x, 'y': y, 'crashed': crashed}
        return obs, float(reward), crashed, truncated, info

    def close(self):
        self._send(0.0, 0.0)
        self.executor.shutdown()
        self.node.destroy_node()


def main():
    """Smoke test: a few episodes of random driving, printing what happens."""
    env = R2Env()
    try:
        for episode in range(3):
            obs, _ = env.reset(seed=episode)
            assert env.observation_space.contains(obs), obs
            total, done, truncated, info = 0.0, False, False, {}
            while not (done or truncated):
                obs, reward, done, truncated, info = env.step(env.action_space.sample())
                total += reward
            print(f'episode {episode}: {env.steps} steps, return {total:.2f}, '
                  f"{'crashed' if info['crashed'] else 'time limit'} at "
                  f"({info['x']:.2f}, {info['y']:.2f})")
    finally:
        env.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
