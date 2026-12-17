from copy import deepcopy
import math

import pytest

from megapolis import straight_route


@pytest.mark.parametrize('angle', [0, math.pi / 2, math.pi, -math.pi / 2, .63])
def test_three_bypass_segments_preserve_every_corner(angle):
    def point(x, y, detour=False):
        return dict(x=x*math.cos(angle)-y*math.sin(angle),
                    y=x*math.sin(angle)+y*math.cos(angle), yaw=angle, detour=detour)
    origin = point(0, 0)
    goals = [point(.4, .2, True), point(.8, .2, True), point(1.2, 0)]
    controls = straight_route.execution_controls(goals, origin)
    assert len(controls) == 6  # stationary pivot + translation per leg
    assert [(p['x'], p['y']) for p in controls[1::2]] == [(p['x'], p['y']) for p in goals]
    for before, after in zip(controls[::2], controls[1::2]):
        assert before['yaw'] == pytest.approx(math.atan2(after['y']-before['y'], after['x']-before['x']))
        assert before['yaw'] == after['yaw']


def test_split_preserves_input_waits_and_multiple_bypasses():
    points = [dict(u=i, v=0, detour=i in (2, 3, 6, 7)) for i in range(1, 10)]
    actions = [dict(type='drive', heading=0, points=points), dict(type='wait', seconds=5)]
    before = deepcopy(actions)
    split = straight_route.split_bus_actions(actions)
    assert actions == before
    assert [a['type'] for _, a in split] == ['drive','drive','turn','drive','drive','turn','drive','wait']
    assert [len(a['points']) for _, a in split if a['type']=='drive'] == [1,3,1,3,1]
    assert split[-1] == (1, actions[-1])


def test_unmarked_routes_unchanged():
    actions = [dict(type='drive', heading=0, points=[dict(u=1, v=.6)])]
    assert straight_route.split_bus_actions(actions) == [(0, actions[0])]


def test_missing_lane_return_is_rejected_before_motion():
    with pytest.raises(ValueError, match='возвращением'):
        straight_route.split_bus_actions([dict(type='drive',heading=0,points=[dict(detour=True)])])
