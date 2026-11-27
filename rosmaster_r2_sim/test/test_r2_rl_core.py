"""Unit tests for scripts/r2_rl_core.py (run: python3 -m pytest rosmaster_r2_sim/test)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import r2_rl_core as core  # noqa: E402


def test_bins_keep_closest_reading_per_sector():
    ranges = [3.0] * 1001
    ranges[10] = 0.6           # something close in the first sector
    bins = core.lidar_bins(ranges, n_bins=24, view_range=3.0)
    assert len(bins) == 24
    assert bins[0] == pytest.approx(0.2)
    assert all(b == 1.0 for b in bins[1:])


def test_bins_treat_bad_readings_as_far():
    bins = core.lidar_bins([math.inf, math.nan, 0.0, 10.0], n_bins=2, view_range=3.0)
    assert bins == [1.0, 1.0]


def test_bins_work_with_fewer_readings_than_bins():
    assert len(core.lidar_bins([1.0, 2.0], n_bins=24)) == 24


def test_min_range_ignores_bad_readings():
    assert core.min_range([math.inf, 0.0, 0.5, 1.0]) == 0.5
    assert core.min_range([math.inf]) == math.inf


def test_action_to_cmd():
    assert core.action_to_cmd(1.0, 0.0) == (core.MAX_SPEED, 0.0)
    assert core.action_to_cmd(-1.0, 0.0)[0] == -core.MAX_REVERSE
    assert core.action_to_cmd(0.0, 1.0) == (0.0, 0.0)   # no speed, no turning
    v, w = core.action_to_cmd(1.0, 1.0)
    # The yaw rate r2_drive turns back into exactly the full steering angle
    assert math.atan(core.WHEEL_BASE * w / v) == pytest.approx(core.STEER_LIMIT)
    assert core.action_to_cmd(5.0, -5.0) == core.action_to_cmd(1.0, -1.0)   # clipped


def test_reward():
    assert core.reward_and_done(0.4, 2.0, 0.0, 0.0) == (0.4, False)
    near, done = core.reward_and_done(0.4, 0.2, 0.0, 0.0)
    assert not done and near < 0.4
    assert core.reward_and_done(0.4, 0.05, 0.0, 0.0) == (-core.CRASH_PENALTY, True)
    assert core.reward_and_done(-0.2, 2.0, -1.9, 0.0)[1]   # backed into a wall the lidar can't see
