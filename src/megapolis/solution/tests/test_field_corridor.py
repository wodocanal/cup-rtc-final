import math

import pytest

from megapolis import field_corridor as corridor
from megapolis import field_grid as grid


def point(x):
    return dict(x=x, y=0., yaw=0.)


def test_clear_corridor_is_not_changed():
    goals = [point(1), point(2)]
    calls = []
    assert corridor.select(goals, lambda s,g: calls.append((s,g)) or True) is goals
    assert calls == [(None,goals)]


def test_local_adjustment_revalidated_from_live_start():
    goals = [point(1), point(2), point(3)]
    def free(s, points):
        return all(p['y'] >= .079 if p['x']==2 else p['y']==0 for p in points)
    track = corridor.select(goals, free)
    assert track == [goals[0],dict(goals[1],y=.08,nominal=dict(x=2,y=0.)),goals[2]]
    assert corridor.select(goals, lambda s,g: len(g)==1 and free(s,g)) is None


def test_blocked_start_never_returns_a_route():
    assert corridor.select([point(1)], lambda s,g: s is not None) is None


@pytest.mark.parametrize('clear_merge', [False, True])
def test_blocked_straight_accepts_checked_opposite_lane_then_prefers_nominal(clear_merge):
    goals = [point(.4), point(.8)]
    def clear(start, path):
        return (start is None and len(path) == 2 and path[0]['y'] > .30
                and (path[1]['y'] > .30 or clear_merge))
    track = corridor.select(goals, clear)
    assert track and clear(None, track)
    assert track[0]['detour']
    assert (track[-1] == goals[-1]) == clear_merge
    assert corridor.select(goals, lambda s, p: True) is goals


@pytest.mark.parametrize('late_result', [False, True])
def test_budget_includes_planner_latency_and_never_starts_an_overdue_probe(monkeypatch, late_result):
    now = [90.]
    monkeypatch.setattr(corridor.time, 'monotonic', lambda: now[0])
    calls = []
    def slow(start, points):
        calls.append(now[0])
        now[0] += 4.1
        return late_result and len(calls) == 2
    goals = [point(1), point(2), point(3)]
    assert corridor.select(goals, slow) is None
    assert calls == [90., 94.1]
    assert corridor.select(goals, slow, deadline=98.) is None
    assert len(calls) == 2


def test_turn_exit_can_require_adjusting_an_already_reachable_guide():
    guides = grid.turn_guides(dict(x=0., y=0., yaw=0.), 12, 1, 0)
    road = grid.small_cell_center(dict(x=0., y=0., yaw=0.), 13, 0)
    goals = [*guides, road]
    # A narrow opening halfway between the last guide and the road.
    mid_y = (guides[-1]['y'] + .08 + road['y']) / 2
    def clear(a, b):
        if b['x'] < road['x']:
            return a is not None or b == guides[0]
        return (a is not None and b == road
                and abs((a['y'] + b['y']) / 2 - mid_y) < .005)
    calls = []
    def plan(start, points):
        calls.append((start, points))
        return all(clear(a, b) for a, b in zip([start, *points], points))
    expected = [guides[0], corridor.shifted(guides[1], .08), road]
    assert corridor.select(goals, plan) == expected
    assert calls[-1] == (None, expected)


@pytest.mark.parametrize('yaw', [0., .73])
@pytest.mark.parametrize('first_cell', [0, 1])
def test_b1_two_returns_and_rejoins_before_c1_right_turn(yaw, first_cell):
    g = dict(x=2., y=-1., yaw=yaw)
    start = grid.small_cell_center(g, 0, 0, .2)
    straight = [grid.small_cell_center(g, cell, 0) for cell in range(first_cell, 3)]
    if first_cell == 0:
        straight[0] = start
    turn = grid.turn_guides(g, 2, 0, 1)
    goals = straight + turn + [grid.small_cell_center(g, 7, 1)]
    obstacles = [(1.33, .42), (1.47, .56)]
    calls = []
    def local(p):
        dx, dy = p['x']-g['x'], p['y']-g['y']
        return dx*math.cos(yaw)+dy*math.sin(yaw), dx*math.sin(yaw)-dy*math.cos(yaw)
    def clear(a, b, centre):
        dx, dy = b[0]-a[0], b[1]-a[1]
        t = ((centre[0]-a[0])*dx + (centre[1]-a[1])*dy)/(dx*dx+dy*dy) if (dx or dy) else 0.
        t = min(1., max(0., t))
        return math.hypot(a[0]+t*dx-centre[0], a[1]+t*dy-centre[1]) > .17
    def oracle(origin, route):
        calls.append((origin, route))
        vertices = [local(p) for p in [origin or start, *route]]
        return all(clear(a,b,c) for a,b in zip(vertices,vertices[1:]) for c in obstacles)
    assert not oracle(None, goals)
    assert not oracle(None, [corridor.shifted(p, .20) for p in straight] + goals[len(straight):])
    route = corridor.select(goals, oracle)
    assert route is not None and calls[-1] == (None, route)
    assert route[-3:] == goals[-3:]  # Back on our lane before changing heading.
    assert route[-3]['x'] == pytest.approx(route[-2]['x'])
    assert route[-3]['y'] == pytest.approx(route[-2]['y'])
    assert route[-3]['yaw'] != route[-2]['yaw']  # Coincident poses are not duplicates.
    uv = [local(p) for p in route[:-2]]
    assert min(v for u,v in uv) >= .20-1e-9
    assert any(v < .39 for u,v in uv)
    assert all(v < .8 for u,v in uv)
    vertices = [local(start), *uv]
    assert all(b[0] >= a[0]-1e-9 and abs(b[1]-a[1]) <= 1.6*(b[0]-a[0])+1e-9
               for a,b in zip(vertices, vertices[1:]))
    track = [start, *route]
    crossings = 0
    for a,b in zip(track, track[1:]):
        for t in (.25, .5, .75):
            p = dict(x=a['x']+t*(b['x']-a['x']), y=a['y']+t*(b['y']-a['y']), yaw=yaw)
            u,v = local(p)
            if .8 <= u < 1.6 and v < .389:
                crossings += 1
                assert grid.oncoming_violation(g, p, 1, 0)
    assert crossings
    assert len(calls[2:]) <= 12  # Whole routes first, before any pointwise ROS actions.
    assert all(origin is None for origin, _ in calls)
    for p in route[:-3]:
        u,v = local(p)
        if abs(v-.6) > 1e-9:
            assert local(p['nominal']) == pytest.approx((u,.6))


def test_detour_rejected_if_only_local_segments_are_clear():
    g = dict(x=0., y=0., yaw=0.)
    goals = [grid.small_cell_center(g, i, 0) for i in (0, 1, 2)]
    attempted = []
    def isolated_only(start, points):
        if len(points) > len(goals):
            assert start is None
            attempted.append(points)
        return len(points) == 1
    assert corridor.select(goals, isolated_only) is None
    assert any(route[-1] == goals[-1] for route in attempted)
    assert any(route[-1].get('detour') for route in attempted)
    assert all(route[-1]['x'] == goals[-1]['x'] for route in attempted)


@pytest.mark.parametrize('heading,cell,axis,left', [
    (0, 13, (2.6, 2.0), (0, -1)),
    (1, 17, (2.0, 2.6), (1, 0)),
    (2, 11, (1.4, 2.0), (0, 1)),
    (3,  7, (2.0, 1.4), (-1, 0)),
])
def test_straight_prefers_own_lane_but_accepts_validated_oncoming_goal(heading, cell, axis, left):
    g = dict(x=1.3, y=-.4, yaw=.73)
    goals = [grid.small_cell_center(g, cell, heading)]
    def position(right):
        return grid.world(g, axis[0] - left[0]*right, axis[1] - left[1]*right)

    probes = []
    def centre_only(start, points):
        p, = points
        xy = (p['x'], p['y'])
        probes.append(xy)
        return xy == pytest.approx(position(0.))

    chosen, = corridor.select(goals, centre_only)
    assert (chosen['x'], chosen['y']) == pytest.approx(position(0.))
    assert chosen['yaw'] == goals[0]['yaw']
    assert len(probes) == 6
    for xy, right in zip(probes, (.20, .16, .12, .08, .04, 0.)):
        assert xy == pytest.approx(position(right))

    # A one-goal exit after a spin can have clearance only in the opposite lane.
    def opposite_only(start, points):
        p, = points
        return start is None and (p['x'], p['y']) == pytest.approx(position(-.12))

    fallback, = corridor.select(goals, opposite_only)
    assert fallback['detour'] and (fallback['x'],fallback['y']) == pytest.approx(position(-.12))
    assert fallback['yaw'] == goals[0]['yaw']
    probes.clear()
    def blocked(start, points):
        probes.append((points[0]['x'], points[0]['y']))
        return False

    assert corridor.select(goals, blocked) is None
    legal = [position(r) for r in (.20, .16, .12, .08, .04, 0., .24, .28, -.04,-.08,-.12,-.16,-.20)]
    assert all(any(xy == pytest.approx(p) for p in legal) for xy in probes)
    assert all(any(xy == pytest.approx(p) for xy in probes) for p in legal)


@pytest.mark.parametrize('heading', [0,math.pi/2,math.pi,-math.pi/2])
def test_shift_uses_road_coordinates_not_map_axes(heading):
    p = dict(x=.5,y=.8,yaw=heading)
    q = corridor.shifted(p,.12)
    dx,dy = q['x']-p['x'],q['y']-p['y']
    assert q['yaw'] == heading
    assert dx*math.cos(heading)+dy*math.sin(heading) == pytest.approx(0)
    assert -dx*math.sin(heading)+dy*math.cos(heading) == pytest.approx(.12)


def _road_probe(monkeypatch, live, gates, latency):
    """Local straight-road oracle: bounded lateral slope and cross-section gaps."""
    now = [0.]
    calls = []
    monkeypatch.setattr(corridor.time, 'monotonic', lambda: now[0])

    def probe(start, path):
        calls.append((now[0], start, path))
        now[0] += latency
        a = live if start is None else start
        for b in path:
            dx, dy = b['x']-a['x'], b['y']-a['y']
            if dx < -1e-9 or abs(dy) > 1.6*dx + 1e-9:
                return False
            for x, lo, hi in gates:
                if dx > 0 and a['x'] <= x <= b['x']:
                    y = a['y'] + dy*(x-a['x'])/dx
                    if not lo <= y <= hi:
                        return False
            a = b
        return True
    return probe, calls


@pytest.mark.parametrize('station', range(3, 14))
@pytest.mark.parametrize('gap', [(.31, .40), (.38, .401), (.27, .29)])
def test_long_leg_finds_local_borrow_and_rejoins_in_budget(monkeypatch, station, gap):
    obstacle_x = station*grid.LANE_OFFSET
    goals = [point(i * grid.SUBCELL) for i in range(9)]
    gates = [(max(0., obstacle_x-.62), -.01, .01), (obstacle_x, *gap),
             (min(goals[-1]['x'], obstacle_x+.62), -.01, .01)]
    probe, calls = _road_probe(monkeypatch, point(-.01), gates, .24)
    route = corridor.select(goals, probe, deadline=8.)
    assert route and route[0] == goals[0] and route[-1] == goals[-1]
    assert calls[-1][1:] == (None, route)
    assert all(start is None for _, start, _ in calls)
    assert {p['x'] for p in goals} <= {p['x'] for p in route}


def test_long_blocked_suffix_keeps_nominal_entry_but_does_not_force_a_merge(monkeypatch):
    goals = [point(i*grid.SUBCELL) for i in range(9)]
    gates = [(.8, -.01, .01), *((p['x'], .31, .40) for p in goals[5:])]
    probe, calls = _road_probe(monkeypatch, point(-.01), gates, .24)
    route = corridor.select(goals, probe, deadline=8.)
    assert route and calls[-1][1:] == (None, route)
    assert route[0] == goals[0] and route[-1]['detour']
    assert {p['x'] for p in goals} <= {p['x'] for p in route}


def test_clear_diagnostic_prefix_at_deadline_is_never_a_result(monkeypatch):
    now = [0.]
    monkeypatch.setattr(corridor.time, 'monotonic', lambda: now[0])
    goals = [point(i*grid.SUBCELL) for i in range(9)]
    prefixes = []

    def probe(start, path):
        assert start is None and now[0] < 8.
        if path == goals[:len(path)] and len(path) < len(goals):
            prefixes.append(path)
            now[0] = 8.
            return True
        return False

    assert corridor.select(goals, probe, deadline=8.) is None
    assert len(prefixes) == 1


def test_retry_can_pass_near_nominal_goal_before_borrowing_to_finish(monkeypatch):
    goals = [point(0.), point(.4)]
    probe, calls = _road_probe(monkeypatch, point(-.01), [(.4, .31, .40)], .24)
    route = corridor.select(goals, probe, deadline=8.)
    assert route and route[0] == goals[0]
    assert route[-1]['nominal'] == {'x': .4, 'y': 0.}
    assert calls[-1][1:] == (None, route)
    assert all(0 <= p['x'] <= .4 for p in route)


def test_retry_with_no_room_to_merge_probes_through_lane_before_timeout(monkeypatch):
    goals = [point(i*grid.SUBCELL) for i in range(4)]
    probe, calls = _road_probe(monkeypatch, dict(point(-.005), y=.36),
                               [(1.19, .35, .37)], .35)
    route = corridor.select(goals, probe, deadline=8.)
    assert route and route[-1]['detour']
    assert calls[-1][1:] == (None, route)
    assert all(start is None for _, start, _ in calls)
    # A later retry must reconsider nominal from the new live pose and costmap.
    fresh, calls = _road_probe(monkeypatch, point(-.005), [], .35)
    assert corridor.select(goals, fresh, deadline=8.) is goals
    assert calls == [(0., None, goals)]


def test_retry_without_any_lateral_room_cannot_skip_the_first_goal(monkeypatch):
    goals = [point(0.), point(.4), point(.8)]
    probe, calls = _road_probe(monkeypatch, point(-.01), [(-.001, .31, .40)], .31)
    assert corridor.select(goals, probe, deadline=8.) is None
    assert calls and all(t < 8. for t, _, _ in calls)
