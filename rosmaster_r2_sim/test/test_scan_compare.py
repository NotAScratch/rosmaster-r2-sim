"""Unit tests for scripts/scan_compare.py (run: python3 -m pytest rosmaster_r2_sim/test)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from scan_compare import classify_beam  # noqa: E402

RANGE_MAX = 12.0


def test_no_return_is_a_miss():
    assert classify_beam(math.inf, 2.0, RANGE_MAX) == 'miss'
    assert classify_beam(13.0, 2.0, RANGE_MAX) == 'miss'


def test_close_reading_is_the_robot_itself():
    assert classify_beam(0.15, 2.0, RANGE_MAX) == 'self'


def test_far_reading_short_of_the_room_is_compared():
    # Something 1 m away where the world expects 2 m is an error, not the robot's body
    assert classify_beam(1.0, 2.0, RANGE_MAX) == 'compare'


def test_return_where_nothing_is_expected_is_compared():
    # A wall missing from the expected world must show up as an error
    assert classify_beam(2.5, math.inf, RANGE_MAX) == 'compare'


def test_match_is_compared():
    assert classify_beam(2.01, 2.0, RANGE_MAX) == 'compare'
