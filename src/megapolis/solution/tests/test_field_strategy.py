import pytest

from megapolis import field_grid
from megapolis.field_mission import (
    STRATEGIC_CENTER,
    STRATEGIC_PARKING,
    Mission,
    corner_site,
    step,
    strategic_next_heading,
    straight_run,
)
from test_field_mission import camera_frame


GRID = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}


def simulate_strategy(direction='right', hidden=None, rules=None, limit=160):
    """Replay the strategic chooser with signs revealed at visited approaches."""
    mission = Mission(GRID, direction, strategy='corner_ring')
    known = mission.routing_snapshot()
    hidden = hidden or {}
    rules = rules or {}
    served, visited, route = set(), set(), []
    state = mission.state
    center_checked = False
    for _ in range(limit):
        known.setdefault(state, set()).update(hidden.get(state, ()))
        known.setdefault(state, set()).update(rules.get(state, ()))
        if ('bus_stop' in known.get(state, ()) and state not in served
                and len(served) < 2):
            served.add(state)
        if len(served) == 2 and state == STRATEGIC_PARKING:
            return route, served, 'parked'
        if state[0] == STRATEGIC_CENTER:
            center_checked = True
        visited.add(state)
        heading = strategic_next_heading(
            state, known, visited, served, center_checked=center_checked)
        if heading is None:
            return route, served, 'stopped'
        destination = step(state[0], heading)
        assert destination is not None
        route.append((state, heading, destination))
        state = destination, heading
    return route, served, 'limit'


def test_known_parking_uses_d2_northeast_mount_and_c1_to_d1_approach():
    mission = Mission(GRID, 'right', strategy='corner_ring')
    assert STRATEGIC_PARKING == (3, 0)
    assert step(2, 0) == STRATEGIC_PARKING[0]
    u, v, road, heading = corner_site(8, 0)
    marker, = mission.observed.values()
    assert marker['id'] == 'fixed:d2:e1:parking'
    assert (road, heading) == STRATEGIC_PARKING
    assert (marker['x'], marker['y']) == pytest.approx(
        field_grid.world(GRID, u * field_grid.CELL, v * field_grid.CELL))
    assert marker['cell'] == 3 and marker['heading'] == 0
    assert marker['applies_at'] == 3
    assert marker['label'] == 'parking'
    assert marker['fixed'] and marker['confirmed'] and marker['actionable']
    assert mission.known == {STRATEGIC_PARKING: {'parking'}}
    assert mission.routing_snapshot(allow_parking=False) == mission.known
    assert not mission.served


@pytest.mark.parametrize('direction', ['right', 'down'])
def test_strategy_reaches_two_actual_stops_then_known_parking(direction):
    route, served, result = simulate_strategy(
        direction, hidden={(1, 0): {'bus_stop'}, (21, 2): {'bus_stop'}})
    assert result == 'parked'
    assert served == {(1, 0), (21, 2)}
    assert any(destination == STRATEGIC_CENTER for _, _, destination in route)
    assert (route[-1][2], route[-1][1]) == STRATEGIC_PARKING
    assert route[-1][0][0] == 2  # Finish at D1 only via C1.


@pytest.mark.parametrize('hidden', [{}, {(21, 2): {'bus_stop'}}])
@pytest.mark.parametrize('direction', ['right', 'down'])
def test_known_parking_never_substitutes_for_a_real_stop(direction, hidden):
    route, served, result = simulate_strategy(direction, hidden=hidden)
    assert any((destination, heading) == STRATEGIC_PARKING
               for _, heading, destination in route)
    assert result != 'parked'
    assert served == set(hidden)
    assert STRATEGIC_PARKING not in served


def test_blocked_c1_approach_uses_e3_before_c5():
    route, served, result = simulate_strategy(
        hidden={(21, 2): {'bus_stop'}, (15, 3): {'bus_stop'}},
        rules={(2, 0): {'no_right'}})
    assert result == 'parked'
    assert served == {(21, 2), (15, 3)}
    center_entry = next((source, heading) for source, heading, destination in route
                        if destination == STRATEGIC_CENTER)
    # E3 -> D3 -> C3 is the first legal central approach after C1 is blocked.
    assert center_entry == ((13, 2), 2)


@pytest.mark.parametrize('stop', [(9, 1), (14, 1), (19, 1), (23, 2), (15, 3)])
@pytest.mark.parametrize('direction', ['right', 'down'])
def test_strategy_handles_stop_at_each_ring_phase(direction, stop):
    _, served, result = simulate_strategy(
        direction, hidden={(1, 0): {'bus_stop'}, stop: {'bus_stop'}})
    assert result == 'parked'
    assert served == {(1, 0), stop}


def test_all_known_stop_targets_preempt_remaining_ring_exploration():
    route, served, result = simulate_strategy(
        hidden={(1, 0): {'bus_stop'}, (21, 2): {'bus_stop'}},
        rules={(2, 0): {'no_right'}, (14, 1): {'no_right'}})
    assert result == 'parked'
    assert served == {(1, 0), (21, 2)}
    # Once the hidden stop has been reached, the final destination is D1;
    # the chooser must not require a full second lap around the field.
    assert (route[-1][2], route[-1][1]) == STRATEGIC_PARKING
    assert len(route) < 40


def test_straight_run_uses_the_same_strategic_chooser():
    mission = Mission(GRID, 'right', strategy='corner_ring')
    known = mission.routing_snapshot()
    chooser = lambda state, current, visited, served, blocked: strategic_next_heading(
        state, current, visited, served, center_checked=mission.center_checked,
        blocked_edges=blocked)
    assert straight_run(1, 0, known, set(), set(), chooser=chooser) == [1, 2]
    assert straight_run(3, 0, known, set(), set(), chooser=chooser) == [3, 4]
    assert straight_run(3, 0, known, set(), {(1, 0), (21, 2)}, chooser=chooser) == [3]


def observe_mount(mission, house, side, label, stamp):
    u, v, road, heading = corner_site(house, side)
    pose = field_grid.small_cell_center(GRID, road, heading)
    packet = camera_frame(pose, field_grid.world(
        GRID, u * field_grid.CELL, v * field_grid.CELL), label)
    mission.observe(pose, packet, stamp)


@pytest.mark.parametrize('direction', ['right', 'down'])
def test_camera_confirmed_stops_finish_at_known_parking(direction):
    mission = Mission(GRID, direction, strategy='corner_ring')
    mounts = {(1, 0): (6, 0), (21, 2): (16, 2), STRATEGIC_PARKING: (8, 0)}
    for index in range(160):
        state = mission.state
        if state in mounts:
            # The parking mount is repeatedly misclassified as a bus stop.
            for stamp in (2 * index + 1, 2 * index + 2):
                observe_mount(mission, *mounts[state], 'bus_stop', stamp)
        known = mission.routing_snapshot()
        labels = known.get(state, ())
        if 'bus_stop' in labels and len(mission.served) < 2:
            mission.served.add(state)
        assert STRATEGIC_PARKING not in mission.served
        if 'parking' in labels and len(mission.served) == 2:
            assert state == STRATEGIC_PARKING
            assert mission.served == {(1, 0), (21, 2)}
            assert all(sign['confirmed'] for sign in mission.observed.values())
            return
        mission.center_checked |= state[0] == STRATEGIC_CENTER
        mission.visited.add(state)
        heading = strategic_next_heading(
            state, known, mission.visited, mission.served,
            center_checked=mission.center_checked)
        assert heading is not None
        mission.state = step(state[0], heading), heading
    pytest.fail('two camera-confirmed stops and known parking not reached')


def test_bus_misclassification_at_parking_is_ignored_even_on_repeat():
    mission = Mission(GRID, 'right', strategy='corner_ring')
    initial_observed = dict(mission.observed)
    for stamp in (1., 2., 3.):
        observe_mount(mission, 8, 0, 'bus_stop', stamp)
        assert mission.routing_snapshot() == {STRATEGIC_PARKING: {'parking'}}
        assert mission.observed == initial_observed
        assert not mission.votes and not mission.served
    for stamp in (4., 5.):
        observe_mount(mission, 6, 0, 'bus_stop', stamp)
    assert mission.routing_snapshot() == {
        STRATEGIC_PARKING: {'parking'}, (1, 0): {'bus_stop'}}


@pytest.mark.parametrize('house,side', [(6, 0), (8, 0), (16, 2)])
def test_camera_parking_is_ignored_at_every_mount(house, side):
    mission = Mission(GRID, 'right', strategy='corner_ring')
    initial_observed = dict(mission.observed)
    for stamp in (1., 2.):
        observe_mount(mission, house, side, 'parking', stamp)
    assert mission.known == mission.routing_snapshot() == {STRATEGIC_PARKING: {'parking'}}
    assert mission.observed == initial_observed
    assert not mission.votes


@pytest.mark.parametrize('label', ['right', 'bus_stop'])
def test_ignored_parking_does_not_suppress_real_sign_in_same_frame(label):
    mission = Mission(GRID, 'right', strategy='corner_ring')
    pose = field_grid.small_cell_center(GRID, 1, 0)
    target = field_grid.world(GRID, 2 * field_grid.CELL, field_grid.CELL)
    packet = camera_frame(pose, target, label)
    packet['detections'] += camera_frame(pose, target, 'parking')['detections']
    for stamp in (1., 2.):
        mission.observe(pose, packet, stamp)
        rules = mission.routing_snapshot()
        if stamp == 2.:
            assert rules[(2 if label == 'right' else 1, 0)] == {label}
        else:
            assert rules == {STRATEGIC_PARKING: {'parking'}}
    assert len(packet['detections']) == 2  # Do not alter shared camera payloads.


@pytest.mark.parametrize('label', ['left', 'right', 'straight', 'no_left', 'no_right'])
@pytest.mark.parametrize('house', [6, 8])
def test_corner_ring_turns_require_two_frames_including_parking_mount(label, house):
    mission = Mission(GRID, 'right', strategy='corner_ring')
    observe_mount(mission, house, 0, label, 1.)
    marker = mission.observed[f'{house}:0:1:0']
    assert not marker['actionable'] and not marker['confirmed']
    assert mission.known == mission.routing_snapshot() == {STRATEGIC_PARKING: {'parking'}}
    observe_mount(mission, house, 0, label, 2.)
    marker = mission.observed[f'{house}:0:1:0']
    assert marker['actionable'] and marker['confirmed']
    assert mission.routing_snapshot() == {
        STRATEGIC_PARKING: {'parking'}, (house - 4, 0): {label}}


@pytest.mark.parametrize('house,label', [(8, 'bus_stop'), (8, 'parking'), (6, 'parking')])
def test_strategy_none_preserves_explicit_scenario_signs(house, label):
    mission = Mission(GRID, 'right', strategy=None)
    assert not mission.known and not mission.observed
    for stamp in (1., 2.):
        observe_mount(mission, house, 0, label, stamp)
    assert mission.routing_snapshot() == {(house - 5, 0): {label}}
    # Explicit manual scenario rules are also left untouched.
    mission.known = {(3, 0): {'bus_stop'}, (23, 0): {'parking'}}
    assert mission.routing_snapshot() == mission.known
