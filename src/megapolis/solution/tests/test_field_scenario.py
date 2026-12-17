import json

import pytest

from megapolis.field_grid import FIELD_SIZE, world
from megapolis.field_scenario import compile_plan, corner_geometry, normalize, route_segments
from megapolis.scenario_clearance import bus_path_clear


def sign(house, side, slot, direction, kind):
    return dict(house=house, side=side, slot=slot, direction=direction, type=kind)


# Signs use the simulator's compass order, not the order returned in steps.
B1_STOP = sign(6, 0, 1, 1, 'bus')
B1_RIGHT = sign(6, 0, 1, 1, 'right')
C2_STRAIGHT = sign(6, 1, 1, 2, 'straight')
C4_STOP = sign(16, 1, 1, 2, 'bus')
B5_PARK = sign(16, 2, 1, 3, 'park')


def layout(**overrides):
    return dict({'signs': [B1_STOP, C2_STRAIGHT, C4_STOP, B5_PARK]}, **overrides)


def test_manual_route_segments_keep_the_turn_pivot_at_the_end_of_the_old_leg():
    plan = compile_plan(dict(
        signs=[], direction='right', route_mode='manual',
        route_cells=[11, 12, 13, 14, 15, 25, 35]))
    assert plan['valid'] and not plan['errors']
    points = plan['route_points']
    segments = route_segments(points)
    assert [(s['heading'], [p['small_cell'] for p in s['points']]) for s in segments] == [
        (0, [12, 13, 14, 15]), (1, [25, 35])]
    assert segments[0]['start'] == points[0]
    # The second leg starts from the same corner that ended the first leg.
    assert segments[1]['start'] == points[4]
    assert segments[0]['points'][-1]['small_cell'] == segments[1]['start']['small_cell']
    assert all(p['heading'] == 0 for p in segments[0]['points'])
    assert all(p['heading'] == 1 for p in segments[1]['points'])


def test_manual_route_can_turn_immediately_from_the_start_cell():
    plan = compile_plan(dict(
        signs=[], direction='right', route_mode='manual',
        route_cells=[11, 21, 31]))
    assert plan['valid'] and not plan['errors']
    assert route_segments(plan['route_points']) == [dict(
        heading=1,
        start={'small_cell': 11, 'heading': 1},
        points=[
            {'small_cell': 21, 'heading': 1},
            {'small_cell': 31, 'heading': 1},
        ])]


def check_route(draft, plan):
    """Replay independently of the compiler: check labels, geometry and service at every step."""
    assert plan['valid'] and not plan['errors']
    steps = plan['steps']
    h = 0 if draft.get('direction', 'right') == 'right' else 1
    assert steps[0] == dict(cell=0, heading=h, labels=[])
    assert (steps[1]['cell'], steps[1]['heading']) == ((1, 5)[h], h)
    moves = (1, 5, -1, -5)
    known = {}
    for s in draft['signs']:
        c = s['house'] + (-5, 1, 5, -1)[s['side']]
        d = (3, 0, 1, 2)[s['direction']]
        label = {'park': 'parking', 'bus': 'bus_stop'}.get(s['type'], s['type'])
        if label not in ('parking', 'bus_stop'):
            c += moves[d]
        known.setdefault((c, d), set()).add(label)
    served, via = set(), list(draft.get('via', []))
    for i, p in enumerate(steps):
        c, h = p['cell'], p['heading']
        assert 0 <= c < 25 and c not in {6, 8, 16, 18} and c not in plan['blocked_cells']
        assert p['labels'] == sorted(known.get((c, h), set()))
        if via and c == via[0]:
            via.pop(0)
        if 'bus_stop' in p['labels']:
            served.add((c, h))
        if 'parking' in p['labels'] and len(served) == 2:
            assert not via and i == len(steps) - 1
        if i + 1 < len(steps):
            dest = steps[i + 1]
            d = dest['heading']
            assert c + moves[d] == dest['cell']
            assert abs(c % 5 - dest['cell'] % 5) + abs(c // 5 - dest['cell'] // 5) == 1
            turn = (d - h) % 4
            assert turn != 2
            legal = {'straight': {0}, 'right': {1}, 'left': {3},
                     'no_left': {0, 1}, 'no_right': {0, 3}}
            for label in p['labels']:
                if label in legal:
                    assert turn in legal[label]
    assert len(served) == 2 and 'parking' in steps[-1]['labels'] and not via


@pytest.mark.parametrize('direction', ['right', 'down'])
def test_realistic_starts_directed_stops_and_junction_rules(direction):
    draft = layout(direction=direction)
    plan = compile_plan(draft)
    check_route(draft, plan)
    if direction == 'right':
        assert [p['cell'] for p in plan['steps']] == [0, 1, 2, 7, 12, 17, 22, 21]
    assert compile_plan(normalize(draft)) == json.loads(json.dumps(plan))
    assert compile_plan(dict(draft, signs=draft['signs'][::-1])) == plan


@pytest.mark.parametrize('kind', ['left', 'right', 'straight', 'no_left', 'no_right'])
def test_mandatory_and_prohibited_turns_apply_only_to_given_approach(kind):
    # B1 east controls C1 eastbound. A mandatory left there points off-board.
    signs = [dict(B1_RIGHT, type=kind), sign(6, 1, 1, 2, 'bus'), C4_STOP, B5_PARK]
    draft = layout(signs=signs)
    plan = compile_plan(draft)
    if kind == 'left':
        assert not plan['valid'] and not plan['steps'] and plan['errors']
    else:
        check_route(draft, plan)
        assert kind in plan['steps'][2]['labels']


def test_via_order_revisits_including_start_and_repeated_cell():
    draft = layout(via=[0, 24, 0, 0, 17, 21])
    plan = compile_plan(draft)
    check_route(draft, plan)
    assert sum(p['cell'] == 0 for p in plan['steps']) >= 3


def test_cannot_drive_past_active_parking_to_finish_via():
    signs = [B1_STOP, sign(8, 0, 1, 1, 'bus'), sign(8, 1, 1, 2, 'park')]
    draft = layout(signs=signs, bus=dict(x=300, y=180, vertical=True))
    check_route(draft, compile_plan(draft))
    via = dict(draft, via=[19])
    check_route(via, compile_plan(via))


@pytest.mark.parametrize('house', [6, 8, 16, 18])
@pytest.mark.parametrize(('side', 'offset', 'road_delta', 'face'), [
    (0, (60,-60), -5, 1), (1, (60,60), 1, 2),
    (2, (-60,60), 5, 3), (3, (-60,-60), -1, 0),
])
def test_exact_downstream_corner_has_one_wall_road_and_face(house, side, offset, road_delta, face):
    cx, cy = 60 + house % 5 * 120, 60 + house // 5 * 120
    assert corner_geometry(house, side) == ((cx+offset[0], cy+offset[1]), house+road_delta, side)
    post = sign(house, side, 1, face, 'bus')
    assert normalize({'signs': [post]})['signs'] == [post]
    for wrong in set(range(4)) - {face}:
        with pytest.raises(ValueError, match='направление'):
            normalize({'signs': [dict(post, direction=wrong)]})


def test_two_stops_in_one_street_require_two_distinct_headings():
    draft = layout(signs=[sign(6, 1, 1, 2, 'bus'), sign(8, 3, 1, 0, 'bus'), B5_PARK])
    plan = compile_plan(draft)
    check_route(draft, plan)
    assert {(p['cell'], p['heading']) for p in plan['steps'] if 'bus_stop' in p['labels']} == {
        (7, 1), (7, 3)}


@pytest.mark.parametrize('x,y,vertical', [
    (300, 120, False), (300, 76, True), (300, 76, False),
    (60, 60, True), (180, 60, False), (300, 180, True),
])
def test_bus_is_checked_on_the_path_instead_of_blocking_whole_cells(x, y, vertical):
    bus = dict(x=x, y=y, vertical=vertical)
    plan = compile_plan(layout(bus=bus))
    assert plan['blocked_cells'] == []
    assert plan['steps'] == compile_plan(layout())['steps']
    grid = dict(x=0, y=0, yaw=0)
    centre = world(grid, x * FIELD_SIZE / 600, y * FIELD_SIZE / 600)
    assert not bus_path_clear(grid, bus, [centre])


@pytest.mark.parametrize('vertical', [False, True])
@pytest.mark.parametrize(('gap', 'safe'), [(28.5, False), (29.5, True)])
def test_bus_clearance_at_c2_boundary_matches_nav2_padded_body(vertical, gap, safe):
    # Both gaps cleared the old simulator radius; only 29.5 clears the padded Nav2 radius.
    bus = dict(x=300, y=120 - (22.5 if vertical else 11.25) - gap, vertical=vertical)
    plan = compile_plan(layout(bus=bus))
    assert plan['blocked_cells'] == []
    grid = dict(x=1.2, y=-.4, yaw=.73)
    nearest = world(grid, 300 * FIELD_SIZE / 600, 120 * FIELD_SIZE / 600)
    assert bus_path_clear(grid, bus, [nearest]) == safe


@pytest.mark.parametrize('direction', ['right', 'down'])
def test_deterministic_bus_branches_replay_against_runtime_clearance(direction):
    grid = dict(x=.8, y=-1.2, yaw=.42)
    scale = FIELD_SIZE / 600
    signs = [B1_STOP, C4_STOP, B5_PARK]
    clearances = set()
    for cell in sorted(set(range(25)) - {6, 8, 16, 18}):
        x, y = 60 + 120 * (cell % 5), 60 + 120 * (cell // 5)
        for vertical in (False, True):
            bus = dict(x=x, y=y, vertical=vertical)
            draft = layout(direction=direction, signs=signs, bus=bus)
            plan = compile_plan(draft)
            assert compile_plan(dict(draft, signs=signs[::-1])) == plan
            assert plan['blocked_cells'] == []
            if not plan['valid']:
                assert plan['errors'] and plan['steps'] == []
                continue
            check_route(draft, plan)
            cells = tuple(p['cell'] for p in plan['steps'])
            centres = [world(grid, (60 + 120 * (c % 5)) * scale,
                             (60 + 120 * (c // 5)) * scale) for c in cells]
            clearances.add(bus_path_clear(grid, bus, centres))
    assert clearances == {True, False}


def test_normalize_drafts_and_compile_disabled_preview_without_mutating_input():
    assert normalize({}) == dict(enabled=False, direction='right', signs=[], bus=None, via=[])
    draft = layout(enabled=True, signs=[B1_STOP], via=[10])
    original = json.loads(json.dumps(draft))
    normalized = normalize(draft)
    assert normalize(normalized) == normalized
    plan = compile_plan(normalized)
    assert not plan['valid'] and not plan['steps'] and 'остановки' in plan['errors'][0]
    normalized['signs'][0]['type'] = 'park'
    normalized['via'].clear()
    assert draft == original
    assert compile_plan(layout(enabled=False))['valid']


@pytest.mark.parametrize('bad', [
    None, [], {'enabled': 1}, {'direction': 'north'}, {'sings': []}, {'signs': {}},
    {'signs': [None]}, {'signs': [{}]}, {'signs': [dict(B1_STOP, house=5)]},
    {'signs': [dict(B1_STOP, side=4)]}, {'signs': [dict(B1_STOP, slot=True)]},
    {'signs': [dict(B1_STOP, slot=2)]}, {'signs': [dict(B1_STOP, direction=0)]},
    {'signs': [dict(B1_STOP, direction='1')]}, {'signs': [dict(B1_STOP, type='parking')]},
    {'signs': [B1_STOP, dict(B1_STOP, direction=3)]},  # Same physical slot, opposite faces.
    {'signs': [B1_STOP, dict(B1_STOP)]},               # Same physical corner twice.
    {'signs': [B1_STOP, dict(B1_STOP, slot=1, type='park')]},
    {'signs': [B1_STOP, C4_STOP, dict(B5_PARK, type='bus')]},
    {'signs': [B5_PARK, dict(C4_STOP, type='park')]},
    {'signs': [B1_RIGHT, dict(B1_RIGHT, slot=0, type='no_right')]},
    {'signs': [B1_STOP] * 17}, {'bus': []}, {'bus': {'x': 300, 'y': 60}},
    {'bus': dict(x=False, y=60, vertical=True)}, {'bus': dict(x=60, y=60, vertical=1)},
    {'bus': dict(x=float('nan'), y=60, vertical=False)},
    {'bus': dict(x=300, y=float('inf'), vertical=False)},
    {'bus': dict(x=598, y=60, vertical=True)}, {'bus': dict(x=120, y=180, vertical=True)},
    {'via': '1'}, {'via': [True]}, {'via': [25]}, {'via': [6]}, {'via': [1.0]},
    {'via': [0] * 65},
])
def test_malformed_layout_rejected_without_partial_plan(bad):
    with pytest.raises(ValueError) as exc:
        normalize(bad)
    assert str(exc.value)
    assert compile_plan(bad) == dict(valid=False, errors=[str(exc.value)], steps=[], blocked_cells=[])
