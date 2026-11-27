"""The RL task itself, kept free of ROS so it can be unit-tested (test/test_r2_rl_core.py).

Task: drive around the room as far as possible without hitting anything.

    observation  N_BINS lidar distances (0 = touching, 1 = far) + the last action
    action       [throttle, steer], each in [-1, 1]
    reward       + forward speed, - being close to obstacles, - CRASH_PENALTY on a crash

r2_rl_env.py connects these functions to the simulator.
"""
import math

N_BINS = 24            # lidar is split into this many sectors; each keeps its closest reading
VIEW_RANGE = 3.0       # m, distances beyond this all look the same ("far")

MAX_SPEED = 0.5        # m/s at throttle = 1 (r2_drive allows 1.0; slower is easier to learn)
MAX_REVERSE = 0.25     # m/s at throttle = -1
WHEEL_BASE = 0.23529   # m, r2_drive.py's default (front steering axis to rear axle)
STEER_LIMIT = 0.6      # rad, the URDF's steering limit

CRASH_DIST = 0.12      # m, a lidar reading this close counts as a crash
NEAR_DIST = 0.35       # m, closer than this costs reward, so it learns to keep clear
NEAR_WEIGHT = 2.0
CRASH_PENALTY = 10.0
ARENA_HALF = 1.80      # m, test_room's walls are at +-2.05; past this the robot has hit one
                       # (the lidar only sees forward, so reversing into a wall is caught here)


def lidar_bins(ranges, n_bins=N_BINS, view_range=VIEW_RANGE):
    """Shrink a raw scan (hundreds of readings) to n_bins numbers in [0, 1].

    Each bin is the closest reading in its sector, divided by view_range.
    Bad readings (inf, nan, 0) count as 'far': Gazebo reports inf when nothing is hit.
    """
    clean = [r if (math.isfinite(r) and r > 0.0) else view_range for r in ranges]
    size = len(clean) / n_bins
    bins = []
    for i in range(n_bins):
        sector = clean[int(i * size):max(int((i + 1) * size), int(i * size) + 1)]
        bins.append(min(min(sector), view_range) / view_range)
    return bins


def min_range(ranges):
    """Closest valid lidar reading in metres (inf if the scan saw nothing)."""
    valid = [r for r in ranges if math.isfinite(r) and r > 0.0]
    return min(valid) if valid else math.inf


def action_to_cmd(throttle, steer):
    """[throttle, steer] in [-1, 1] -> (linear.x, angular.z) for /cmd_vel.

    /cmd_vel wants a yaw rate, but a car can only turn while it moves, so the policy picks a
    steering angle and we convert it: yaw rate = speed * tan(angle) / wheel base.
    """
    throttle = max(-1.0, min(1.0, throttle))
    steer = max(-1.0, min(1.0, steer))
    v = throttle * (MAX_SPEED if throttle >= 0 else MAX_REVERSE)
    w = v * math.tan(steer * STEER_LIMIT) / WHEEL_BASE
    return v, w


def reward_and_done(forward_speed, closest, x, y):
    """Reward for one step, and whether the episode ended in a crash.

    forward_speed  m/s along the robot's heading (ground truth; negative when reversing)
    closest        closest lidar reading, m
    x, y           robot position in the world, m
    """
    crashed = closest < CRASH_DIST or abs(x) > ARENA_HALF or abs(y) > ARENA_HALF
    if crashed:
        return -CRASH_PENALTY, True
    reward = forward_speed                      # going forward is good, reversing costs
    if closest < NEAR_DIST:
        reward -= NEAR_WEIGHT * (NEAR_DIST - closest)
    return reward, False
