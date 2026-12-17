"""Absolute field headings converted to a stable odometry turn target."""
import math


def odom_target(grid_yaw, heading, map_yaw, odom_yaw):
    """Use map and odom yaw sampled at the same time, once per manoeuvre."""
    values = (grid_yaw, map_yaw, odom_yaw)
    if not all(math.isfinite(value) for value in values) or heading not in range(4):
        raise ValueError('Invalid field heading reference')
    desired = grid_yaw - heading * math.pi / 2
    return odom_yaw + math.remainder(desired - map_yaw, math.tau)


def time_allowance(delta):
    # Allow acceleration, braking and a slower configured profile. This is a
    # deadline, not a delay: successful turns return immediately.
    return max(10, math.ceil(4. + abs(delta) / .1))
