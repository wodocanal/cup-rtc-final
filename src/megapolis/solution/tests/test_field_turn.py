import math

import pytest

from megapolis import field_turn


@pytest.mark.parametrize('heading', range(4))
@pytest.mark.parametrize('grid_yaw', [-3.1, -.7, 0., 3.1])
@pytest.mark.parametrize('error', [-.3, .2])
def test_target_is_absolute_grid_heading_not_relative_quarter_turn(heading, grid_yaw, error):
    map_yaw = grid_yaw + error
    odom_yaw = 2.6
    target = field_turn.odom_target(grid_yaw, heading, map_yaw, odom_yaw)
    reached_map = map_yaw + target - odom_yaw
    assert math.remainder(reached_map - (grid_yaw-heading*math.pi/2), math.tau) == pytest.approx(0.)
    assert abs(target-odom_yaw) <= math.pi


def test_new_turn_refreshes_map_odom_offset_after_drift():
    first = field_turn.odom_target(.7, 1, .7, 1.2)
    second = field_turn.odom_target(.7, 2, .7-math.pi/2+.15, first)
    assert second-first == pytest.approx(-math.pi/2-.15)


@pytest.mark.parametrize('value', [math.nan, math.inf])
def test_invalid_reference_rejected(value):
    with pytest.raises(ValueError):
        field_turn.odom_target(0., 0, value, 0.)


@pytest.mark.parametrize('delta,seconds', [(0.,10), (math.pi/2,20), (-math.pi/2,20), (math.pi,36)])
def test_timeout_includes_braking_margin(delta, seconds):
    assert field_turn.time_allowance(delta) == seconds
