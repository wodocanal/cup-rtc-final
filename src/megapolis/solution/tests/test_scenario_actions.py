"""Companion action contract tests; no ROS, hardware or map calibration needed."""
from copy import deepcopy
import hashlib
import json
import math

import pytest

from megapolis import field_grid, field_scenario, scenario_actions
from megapolis.scenario_actions import compile_actions, snap_bus, validate_action_plan
from megapolis.scenario_clearance import (
    BODY_RADIUS_M, bus_path_clear, virtual_bus_center_path_clear,
)


def layout(route=None, **kwargs):
    return dict(route_mode='manual', direction='right',
                route_cells=route if route is not None else list(range(11, 20)), **kwargs)


def seal(payload):
    body = {k: v for k, v in payload.items() if k != 'revision'}
    payload['revision'] = hashlib.sha256(json.dumps(
        body, sort_keys=True, separators=(',', ':'), ensure_ascii=True,
        allow_nan=False).encode('utf-8')).hexdigest()
    return payload


def drive_points(payload):
    return [p for a in payload['actions'] if a['type'] == 'drive' for p in a['points']]


def cells(payload):
    return [11 if payload['direction'] == 'right' else 10] + [p['small_cell'] for p in drive_points(payload)]


@pytest.mark.parametrize('direction,small,u,h', [('right', 11, .6, 0), ('down', 10, .2, 1)])
def test_start_matches_field_grid_and_single_point_stop(direction, small, u, h):
    draft = dict(route_mode='manual', direction=direction, route_cells=[small], route_stops=[0])
    payload = compile_actions(draft)
    assert payload['start'] == dict(u=u, v=.6, heading=h)
    assert payload['actions'] == [dict(type='wait', seconds=5)]
    grid = dict(x=0., y=0., yaw=0.)
    pose = field_grid.start(grid, direction)
    assert (u, .6) == pytest.approx((pose['x'], -pose['y']))
    assert validate_action_plan(payload, direction) == payload
    assert compile_actions(dict(draft, route_stops=[]))['actions'] == []


def test_manifest_contract_determinism_copy_and_precompiled_plan():
    draft = layout([11, 12, 13, 14, 15, 25, 35], route_stops=[0, 2, 4, 6])
    original = deepcopy(draft)
    plan = field_scenario.compile_plan(draft)
    original_plan = deepcopy(plan)
    result = compile_actions(draft, plan)
    assert result == compile_actions(draft) == compile_actions(dict(reversed(list(draft.items()))))
    assert draft == original and plan == original_plan
    assert {k: result[k] for k in ('version', 'frame', 'cell_size_m', 'field_size_m')} == dict(
        version=1, frame='field_grid', cell_size_m=.8, field_size_m=4.)
    assert seal(deepcopy(result)) == result
    assert validate_action_plan(json.loads(json.dumps(result))) == result
    copy = validate_action_plan(result)
    copy['actions'].clear()
    assert result['actions']


def test_shared_pivot_and_wait_sequence():
    result = compile_actions(layout([11, 12, 13, 14, 15, 25, 35], route_stops=[0, 2, 4, 6]))
    assert [a['type'] for a in result['actions']] == [
        'wait', 'drive', 'wait', 'drive', 'wait', 'turn', 'drive', 'wait']
    drives = [a for a in result['actions'] if a['type'] == 'drive']
    assert [a['heading'] for a in drives] == [0, 0, 1]
    assert [[p['small_cell'] for p in a['points']] for a in drives] == [[12, 13], [14, 15], [25, 35]]
    assert drives[1]['points'][-1] == dict(u=2.2, v=.6, small_cell=15)
    assert drives[2]['points'][0] == dict(u=2.2, v=1., small_cell=25)


def test_initial_heading_is_layout_direction_not_first_leg():
    result = compile_actions(layout([11, 21, 31], route_stops=[0]))
    assert result['start']['heading'] == 0
    assert result['actions'][:2] == [dict(type='wait', seconds=5), dict(type='turn', heading=1)]
    down = compile_actions(dict(route_mode='manual', direction='down', route_cells=[10, 11, 12]))
    assert down['start']['heading'] == 1
    assert down['actions'][0] == dict(type='turn', heading=0)


@pytest.mark.parametrize('direction', ['right', 'down'])
def test_default_blind_is_contiguous_deterministic_and_lane_correct(direction):
    draft = dict(route_mode='blind', direction=direction)
    result = compile_actions(draft)
    assert result == compile_actions(draft)
    route = cells(result)
    assert route[0] == (11 if direction == 'right' else 10)
    visited = {s // 20 * 5 + s % 10 // 2 for s in route}
    assert visited == set(range(25)) - field_grid.HOUSE_CELLS
    assert route[-1] // 20 * 5 + route[-1] % 10 // 2 == 5
    for a, b in zip(route, route[1:]):
        delta = b % 10 - a % 10, b // 10 - a // 10
        assert abs(delta[0]) + abs(delta[1]) == 1
        for small in (a, b):
            col, row = small % 10 // 2, small // 20
            if col % 2 == row % 2:
                continue
            if row % 2 == 0:
                assert delta == ((1, 0) if small // 10 % 2 else (-1, 0))
            else:
                assert delta == ((0, 1) if small % 2 == 0 else (0, -1))
    assert len(route) < 160
    assert validate_action_plan(result) == result


@pytest.mark.parametrize('direction', ['right', 'down'])
def test_default_blind_with_bus_compiles_to_virtual_center_actions(direction):
    bus = dict(x=180, y=90, vertical=False)
    result = compile_actions(dict(route_mode='blind', direction=direction, bus=bus))
    assert any(p.get('detour') for p in drive_points(result))
    grid = dict(x=0., y=0., yaw=0.)
    xy = [(p['u'], -p['v']) for p in [result['start'], *drive_points(result)]]
    assert virtual_bus_center_path_clear(grid, bus, xy)
    assert not bus_path_clear(grid, bus, xy)
    assert validate_action_plan(result) == result


@pytest.mark.parametrize('raw,expected', [
    (dict(x=153, y=100, vertical=False), dict(x=180, y=90, vertical=False)),
    (dict(x=210, y=12, vertical=False), dict(x=180, y=30, vertical=False)),
    (dict(x=10, y=151, vertical=True), dict(x=30, y=180, vertical=True)),
    (dict(x=100, y=210, vertical=True), dict(x=90, y=180, vertical=True)),
    (dict(x=60, y=60, vertical=True), dict(x=30, y=60, vertical=True)),
    (dict(x=60, y=60, vertical=False), dict(x=60, y=30, vertical=False)),
    (dict(x=599, y=599, vertical=False), dict(x=540, y=570, vertical=False)),
])
def test_snap_bus(raw, expected):
    before = deepcopy(raw)
    assert snap_bus(raw) == expected
    assert snap_bus(expected) == expected
    assert raw == before


@pytest.mark.parametrize('bus', [
    None, {}, dict(x=180, y=180, vertical=False),
    dict(x=-1, y=30, vertical=False), dict(x=600, y=30, vertical=False),
    dict(x=30, y=600, vertical=True), dict(x=True, y=30, vertical=True),
    dict(x=30, y=30, vertical=1), dict(x=math.nan, y=30, vertical=False),
    dict(x=30, y=math.inf, vertical=False), dict(x=30, y=30, vertical=False, yaw=0),
])
def test_snap_rejects_invalid_bus(bus):
    with pytest.raises(ValueError):
        snap_bus(bus)


BUS_CASES = [
    ('right', list(range(11, 20)), dict(x=180, y=90, vertical=False), 0, {12, 13}, 'v', -.2),
    ('right', [11, 12, 13, 14, 4, 3, 2, 1, 0], dict(x=180, y=30, vertical=False), 2, {2, 3}, 'v', .2),
    ('down', list(range(10, 100, 10)), dict(x=30, y=180, vertical=True), 1, {20, 30}, 'u', .2),
    ('down', [10, 20, 30, 40, 41, 31, 21, 11, 1], dict(x=90, y=180, vertical=True), 3, {21, 31}, 'u', -.2),
]


@pytest.mark.parametrize('direction,route,bus,heading,changed,axis,shift', BUS_CASES)
def test_bus_bypass_only_changes_matching_cell_lane_heading(direction, route, bus, heading, changed, axis, shift):
    draft = dict(route_mode='manual', direction=direction, route_cells=route)
    nominal = compile_actions(draft)
    actual = compile_actions(dict(draft, bus=bus))
    assert cells(actual) == cells(nominal)
    assert actual['start'] == nominal['start']
    assert validate_action_plan(actual) == actual
    center = (int(bus['x' if axis == 'u' else 'y'] // 120) + .5) * .8
    along = 'v' if axis == 'u' else 'u'
    seen = set()
    for before, after in zip(nominal['actions'], actual['actions']):
        assert before.keys() == after.keys()
        if before['type'] != 'drive':
            assert before == after
            continue
        assert before['heading'] == after['heading']
        for a, b in zip(before['points'], after['points']):
            assert b[along] == a[along]
            if a != b:
                assert after['heading'] == heading and a['small_cell'] in changed
                assert b == dict(a, **{axis: round(a[axis] + shift, 8)}, detour=True)
                assert b[axis] == pytest.approx(center)
                seen.add(a['small_cell'])
            else:
                assert 'detour' not in b
    assert seen == changed
    # Virtual centre guidance passes, but the unchanged full-body guard rejects
    # this geometry. A compiled manifest is NOT a physical-clearance certificate.
    for angle in (0., .73, -2.1):
        grid = dict(x=4.5, y=-1., yaw=angle)
        points = [actual['start'], *drive_points(actual)]
        xy = [field_grid.world(grid, p['u'], p['v']) for p in points]
        assert virtual_bus_center_path_clear(grid, bus, xy)
        assert not bus_path_clear(grid, bus, xy)
        for a, b in zip(points, points[1:]):
            # Independent centre-only check along the connecting segments.
            for t in (i / 100 for i in range(101)):
                u, v = a['u'] + t * (b['u'] - a['u']), a['v'] + t * (b['v'] - a['v'])
                hx, hy = (.075, .15) if bus['vertical'] else (.15, .075)
                assert (abs(u - bus['x'] / 150.) > hx
                        or abs(v - bus['y'] / 150.) > hy)


@pytest.mark.parametrize('direction,route,bus,heading,changed,axis,shift', BUS_CASES)
@pytest.mark.parametrize('distance', [0., .1, .199, .201, .3, -.2])
def test_validator_rejects_non_center_detours_in_all_directions(
        direction, route, bus, heading, changed, axis, shift, distance):
    payload = compile_actions(dict(route_mode='manual', direction=direction,
                                   route_cells=route, bus=bus))
    point = next(p for p in drive_points(payload) if p.get('detour'))
    point[axis] = round(point[axis] - shift + math.copysign(1., shift) * distance, 8)
    with pytest.raises(ValueError, match='поперечный центр'):
        validate_action_plan(seal(payload))


@pytest.mark.parametrize('vertical', [False, True])
def test_virtual_bus_policy_still_checks_segments_contacts_and_invalid_points(vertical):
    grid = dict(x=0., y=0., yaw=0.)
    bus = dict(x=0., y=0., vertical=vertical)
    def check(*uv):
        return virtual_bus_center_path_clear(grid, bus, [(u, -v) for u, v in uv])
    half_y = .15 if vertical else .075
    assert not check((-1., 0.), (1., 0.))
    assert not check((-1., half_y), (1., half_y))
    assert not check((0., half_y))
    assert not check((0., 0.))
    assert not check((math.nan, 1.))
    assert not check((1., math.inf))
    assert not check()
    assert check((-1., .2), (1., .2))
    assert not bus_path_clear(grid, bus, [(-1., -.2), (1., -.2)])


@pytest.mark.parametrize('direction,route,bus,heading,changed,axis,shift', BUS_CASES[:1] + BUS_CASES[2:3])
def test_opposite_lane_remains_exactly_nominal(direction, route, bus, heading, changed, axis, shift):
    bus = dict(bus)
    bus['x' if bus['vertical'] else 'y'] += 60 if bus['vertical'] else -60
    draft = dict(route_mode='manual', direction=direction, route_cells=route)
    assert compile_actions(dict(draft, bus=bus)) == compile_actions(draft)


def test_bus_snap_used_for_geometry_and_revision():
    draft = layout(bus=dict(x=153, y=100, vertical=False))
    assert compile_actions(draft) == compile_actions(dict(draft, bus=snap_bus(draft['bus'])))


@pytest.mark.parametrize('draft', [
    layout([11, 12, 13, 14, 15], route_stops=[2], bus=dict(x=180, y=90, vertical=False)),
    layout([11, 12, 13, 14, 15, 25, 35], bus=dict(x=300, y=90, vertical=False)),
    layout([11, 12, 13], bus=dict(x=180, y=90, vertical=False)),
    layout(bus=dict(x=60, y=90, vertical=False)),
    layout([11, 12, 13, 14, 13, 12, 11], bus=dict(x=180, y=90, vertical=False)),
])
def test_blocked_mandatory_or_wrong_heading_route_fails_actionably(draft):
    with pytest.raises(ValueError, match='Автобус.*[Пп]ереместите'):
        compile_actions(draft)


@pytest.mark.parametrize('draft', [
    layout([11, 12, 13, 14, 15], route_stops=[1], bus=dict(x=180, y=90, vertical=False)),
    layout([11, 12], bus=dict(x=180, y=90, vertical=False)),
    layout([11, 12, 13, 14, 4], bus=dict(x=300, y=90, vertical=False)),
    layout([11], bus=dict(x=60, y=90, vertical=False)),
])
def test_fixed_points_keep_full_body_guard_even_when_virtual_center_is_clear(draft):
    nominal = compile_actions(dict(draft, bus=None))
    first_leg = next((a['points'] for a in nominal['actions'] if a['type'] == 'drive'), [])
    points = [nominal['start'], *first_leg]
    xy = [(p['u'], -p['v']) for p in points]
    grid = dict(x=0., y=0., yaw=0.)
    assert virtual_bus_center_path_clear(grid, draft['bus'], xy)
    assert not bus_path_clear(grid, draft['bus'], xy)
    with pytest.raises(ValueError, match='Автобус.*[Пп]ереместите'):
        compile_actions(draft)


def test_unrelated_stops_and_corner_preserved_with_bus():
    draft = layout([11, 12, 13, 14, 15, 25, 35], route_stops=[0, 3, 4, 6])
    a = compile_actions(draft)
    b = compile_actions(dict(draft, bus=dict(x=180, y=90, vertical=False)))
    assert [x for x in a['actions'] if x['type'] != 'drive'] == [x for x in b['actions'] if x['type'] != 'drive']
    for x, y in zip(a['actions'], b['actions']):
        if x['type'] == 'drive':
            assert x['points'][-1] == y['points'][-1]


def test_validator_does_not_compile_or_transform_map(monkeypatch):
    result = compile_actions(layout())
    def unexpected(*args, **kwargs):
        pytest.fail('Manifest consumer must not compile or transform map coordinates')
    monkeypatch.setattr(field_scenario, 'compile_plan', unexpected)
    monkeypatch.setattr(field_grid, 'world', unexpected)
    assert validate_action_plan(result) == result


def test_compiler_does_not_use_world_calibration(monkeypatch):
    draft = layout(bus=dict(x=180, y=90, vertical=False))
    result = compile_actions(draft)
    monkeypatch.setattr(field_grid, 'world', lambda *args: pytest.fail('Map transform in pure compiler'))
    assert compile_actions(draft) == result


@pytest.mark.parametrize('draft,match', [
    ({}, 'manual.*blind'),
    (dict(route_mode='signs'), 'manual.*blind'),
    (layout([]), 'Некорректный план'),
    (layout([11, 13]), '.'),
    (layout([11, 21, 22]), '.'),
])
def test_invalid_layout_and_legacy_modes(draft, match):
    with pytest.raises(ValueError, match=match):
        compile_actions(draft)


@pytest.mark.parametrize('mutate', [
    lambda p: p.update(valid=False),
    lambda p: p['route_points'][0].update(small_cell=1),
    lambda p: p['route_points'][0].update(heading=1),
    lambda p: p['route_points'][1].update(stop_seconds=5),
    lambda p: p['route_points'][1].update(stop_seconds=True),
    lambda p: p['route_points'].pop(),
])
def test_bad_precompiled_plan_is_not_trusted(mutate):
    draft = layout()
    plan = field_scenario.compile_plan(draft)
    mutate(plan)
    with pytest.raises(ValueError):
        compile_actions(draft, plan)


@pytest.mark.parametrize('mutate', [
    lambda p: p.update(version=True), lambda p: p.update(version=2),
    lambda p: p.update(frame='map'), lambda p: p.update(direction='north'),
    lambda p: p.update(cell_size_m=True), lambda p: p.update(field_size_m=5.),
    lambda p: p.update(extra=1), lambda p: p['start'].update(u=.2),
    lambda p: p['start'].update(heading=True), lambda p: p['start'].update(v=math.inf),
    lambda p: p['actions'][0].update(heading=1), lambda p: p['actions'][0].update(heading=4),
    lambda p: p['actions'][0].update(points=[]), lambda p: p['actions'][0].update(type='teleport'),
    lambda p: p['actions'][0]['points'][0].update(u=math.nan),
    lambda p: p['actions'][0]['points'][0].update(v=4.1),
    lambda p: p['actions'][0]['points'][0].update(u=True),
    lambda p: p['actions'][0]['points'][0].update(small_cell=12.),
    lambda p: p['actions'][0]['points'][0].update(small_cell=22),
    lambda p: p['actions'][0]['points'][0].update(small_cell=14),
    lambda p: p['actions'][0]['points'][0].update(v=.5),
    lambda p: p['actions'][0]['points'][0].update(detour=1),
    lambda p: p['actions'][0]['points'][0].update(detour=True, u=1.1),
    lambda p: p['actions'][0]['points'][0].update(detour=True, v=.2),
    lambda p: p['actions'][0]['points'][0].update(detour=True, v=.7),
    lambda p: p['actions'].insert(0, dict(type='wait', seconds=5.)),
    lambda p: p['actions'].insert(0, dict(type='wait', seconds=True)),
    lambda p: p['actions'].insert(0, dict(type='wait', seconds=4)),
    lambda p: p['actions'].insert(0, dict(type='wait', seconds=5, u=.6)),
    lambda p: p['actions'].insert(0, dict(type='turn', heading=0)),
    lambda p: p['actions'].append(dict(type='turn', heading=1)),
])
def test_strict_manifest_rejection_even_with_fresh_digest(mutate):
    payload = compile_actions(layout())
    mutate(payload)
    try:
        seal(payload)
    except ValueError:  # Non-finite values cannot be canonical JSON either.
        pass
    with pytest.raises(ValueError):
        validate_action_plan(payload)


def test_revision_tampering_and_direction_mismatch():
    payload = compile_actions(layout())
    payload['actions'].insert(0, dict(type='wait', seconds=5))
    with pytest.raises(ValueError, match='revision'):
        validate_action_plan(payload)
    seal(payload)
    with pytest.raises(ValueError, match='direction'):
        validate_action_plan(payload, 'down')
    assert validate_action_plan(payload, 'right') == payload


@pytest.mark.parametrize('actions', [
    [dict(type='wait', seconds=5), dict(type='wait', seconds=5)],
    [dict(type='turn', heading=1), dict(type='turn', heading=2)],
    [dict(type='drive', heading=0, points=[dict(u=1., v=.4, small_cell=12, detour=True)]), dict(type='wait', seconds=5)],
    [dict(type='drive', heading=0, points=[dict(u=1., v=.4, small_cell=12, detour=True)]),
     dict(type='turn', heading=3), dict(type='drive', heading=3, points=[dict(u=1., v=.2, small_cell=2)])],
    [dict(type='drive', heading=0, points=[dict(u=1., v=.4, small_cell=12, detour=True)])],
])
def test_unsafe_sequences(actions):
    payload = compile_actions(layout())
    payload['actions'] = actions
    with pytest.raises(ValueError):
        validate_action_plan(seal(payload))


def test_action_and_total_point_limits(monkeypatch):
    payload = compile_actions(layout())
    split = compile_actions(layout([11, 12, 13], route_stops=[1]))
    monkeypatch.setattr(scenario_actions, 'MAX_ACTIONS', 0)
    with pytest.raises(ValueError, match='actions'):
        validate_action_plan(payload)
    monkeypatch.setattr(scenario_actions, 'MAX_ACTIONS', 1024)
    monkeypatch.setattr(scenario_actions, 'MAX_POINTS', 2)
    with pytest.raises(ValueError, match='points'):
        validate_action_plan(payload)
    monkeypatch.setattr(scenario_actions, 'MAX_POINTS', 1)
    with pytest.raises(ValueError, match='Общее число точек'):
        validate_action_plan(split)


def test_bus_clearance_radius_is_not_used_as_lane_shift():
    result = compile_actions(layout(bus=dict(x=180, y=90, vertical=False)))
    shifts = [.6 - p['v'] for p in drive_points(result) if p.get('detour')]
    assert shifts == pytest.approx([.2, .2])
    assert BODY_RADIUS_M == math.hypot(.135, .140)
    assert .2 - .075 < BODY_RADIUS_M
