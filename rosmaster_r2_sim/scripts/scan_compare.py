"""Sorting lidar beams for comparing a scan with the expected room (no ROS needed)."""
import math

SELF_MAX = 0.25     # m: readings this close are the robot's own body (it is ~0.2 m across)


def classify_beam(measured, expected, range_max, self_max=SELF_MAX):
    """'miss' (no return), 'self' (the robot's own body), or 'compare' (check against expected).

    Only a reading closer than the robot's own size counts as 'self'. Anything else, even a
    return where nothing was expected, is compared, so a missing wall shows up as an error.
    """
    if not math.isfinite(measured) or measured > range_max:
        return 'miss'
    if measured < self_max and measured < expected - 0.2:
        return 'self'
    return 'compare'
