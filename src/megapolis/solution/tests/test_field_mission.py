import math

import pytest

from megapolis import field_corridor, field_grid
from megapolis.field_mission import LANE_OFFSET, Mission, corner_site, lane, next_heading, step, straight_run

GRID = dict(x=0, y=0, yaw=0)


@pytest.mark.parametrize('heading', range(4))
def test_mission_straight_can_use_street_axis_without_crossing_it(heading):
    grid = dict(x=-1., y=2., yaw=.71)
    street = 12 + (1, 5, -1, -5)[heading]
    goal = lane(grid, street, heading, -.2)
    axis = field_grid.world(grid, (street%5+.5)*.8, (street//5+.5)*.8)
    def centre_only(start, points):
        p, = points
        left = (-(p['x']-axis[0])*math.sin(p['yaw'])
                + (p['y']-axis[1])*math.cos(p['yaw']))
        assert left < 1e-9
        return abs(left) < 1e-9
    assert field_corridor.select([goal], centre_only, lane_offset=LANE_OFFSET) is not None


def test_straights_end_at_turns_and_unserved_stops():
    visited={(0,0)}
    assert straight_run(1,0,{},visited,set())==[1,2,3,4]
    assert straight_run(1,0,{(2,0):{'right'}},visited,set())==[1,2]
    signs={(1,0):{'bus_stop'},(3,0):{'parking'}}
    assert straight_run(1,0,signs,visited,set())==[1]
    assert straight_run(1,0,signs,visited,{(1,0),(5,1)})==[1,2,3]
    assert visited=={(0,0)}


def frame(label, cx, depth, width=640, confidence=.9):
    fx=width/(2*math.tan(math.radians(32)))
    bw=fx*(.0667 if label=='bus_stop' else .1)/depth
    bh=fx*(.0257 if label=='obstacle' else .1)/depth
    return dict(image=dict(width=width,height=width*.75),detections=[dict(
        label=label,confidence=confidence,center=dict(x=cx),
        bbox=dict(x=cx-bw/2,y=width*.375-bh/2,width=bw,height=bh))])


def camera_frame(pose, target_xy, label, camera_forward=0., confidence=.9, width=640):
    dx, dy = target_xy[0]-pose['x'], target_xy[1]-pose['y']
    co, si = math.cos(pose['yaw']), math.sin(pose['yaw'])
    depth = dx*co + dy*si - camera_forward
    left = -dx*si + dy*co
    cx = width/2 * (1-left/depth/math.tan(math.radians(32)))
    assert depth > 0 and 0 < cx < width
    return frame(label, cx, depth, width, confidence)


def test_directed_exploration_serves_stops_and_parks():
    mission = Mission(GRID, 'right')
    layout = {(1,0):{'bus_stop'}, (23,2):{'bus_stop'}, (5,3):{'parking'}}
    for _ in range(140):
        state = mission.state
        signs = layout.get(state, set())
        mission.known[state] = signs
        if 'bus_stop' in signs:
            mission.served.add(state)
        if len(mission.served)==2 and 'parking' in signs:
            return
        mission.visited.add(state)
        d=next_heading(state,mission.known,mission.visited,mission.served)
        assert d is not None
        mission.state=(step(state[0],d),d)
    assert False, 'mission did not finish'


def test_distant_parking_routes_only_after_two_recent_frames_and_stays_confirmed():
    m = Mission(GRID,'down')
    pose = dict(x=.59, y=-3.54, yaw=math.pi/2)
    depth = 2.58
    cx = 320*(1+(.8-pose['x'])/depth/math.tan(math.radians(32)))
    m.observe(pose,frame('parking',cx,depth,confidence=.70),1.)
    assert not m.routing_snapshot()
    m.observe(pose,frame('parking',cx,depth,confidence=.7835),6.)
    marker, = m.observed.values()
    assert marker['unique'] and not marker['actionable'] and not marker['confirmed']
    assert not m.known and not m.routing_snapshot()
    m.observe(pose,frame('parking',cx,depth,confidence=.7835),6.5)
    marker, = m.observed.values()
    assert marker['confirmed'] and marker['actionable']
    assert m.known == m.routing_snapshot() == {(5,3):{'parking'}}
    served = {(7,1),(17,1)}
    assert next_heading((10,3),m.routing_snapshot(),set(),served) == 3
    assert straight_run(5,3,m.routing_snapshot(),set(),served) == [5]
    other_pose=lane(GRID,0,0,.05)
    packet=camera_frame(other_pose,(1.6,-.8),'parking')
    for stamp in (7.,8.):
        m.observe(other_pose,packet,stamp)
    assert m.routing_snapshot() == {(1,0):{'parking'}, (5,3):{'parking'}}
    assert m.observed['6:0:1:0']['actionable'] and m.observed[marker['id']]['actionable']


def test_a2_prior_guides_search_without_a_finish_or_illegal_turn():
    served = {(7,1),(17,1)}
    assert next_heading((10,3),{},set(),served) == 3
    assert straight_run(5,3,{},set(),served) == [5]
    assert next_heading((5,3),{},{(5,3)},served) == 3
    assert next_heading((10,3),{(10,3):{'right'}},set(),served) == 0


def test_shortest_complete_itinerary_beats_nearest_stop_first():
    state = (0,0)
    known = {(1,2):{'bus_stop'},(11,2):{'bus_stop'},(5,3):{'parking'}}
    served, visited = set(), set()
    route = []
    while state != (5,3) or len(served)!=2:
        assert len(route) < 24
        if 'bus_stop' in known.get(state, ()):
            served.add(state)
        visited.add(state)
        d = 0 if not route else next_heading(state,known,visited,served)
        state = step(state[0], d), d
        route.append(state)
    assert len(route) == 23  # The nearest-stop-first itinerary takes 27 edges.


def test_restrictions_and_blocked_routes():
    assert next_heading((2,0),{(2,0):{'right'}},set(),set())==1
    assert next_heading((0,0),{(0,0):{'left'}},set(),set()) is None
    assert step(1,1) is None


def arrival_states():
    return {(other, h) for c in range(25) if c not in field_grid.HOUSE_CELLS
            for h in range(4) if (other := step(c, h)) is not None}


@pytest.mark.parametrize('start_heading', [0, 1])
def test_straight_runs_exhaust_all_arrival_headings(start_heading):
    state = (0, start_heading)
    visited = {state}
    # With fixed rules a replan must not repeat the same state and coverage.
    plans = set()
    while True:
        key = state, frozenset(visited)
        assert key not in plans, 'planner is circulating without new coverage'
        plans.add(key)
        d = next_heading(state, {}, visited, set())
        if d is None:
            break
        cells = straight_run(step(state[0], d), d, {}, visited, set())
        visited.update((c, d) for c in cells)
        state = (cells[-1], d)
    assert visited == arrival_states() | {(0, start_heading)}


def test_hidden_stop_on_reverse_approach_after_all_cells_were_visited():
    # Simulate the gateway: only reveal the second stop when we arrive facing west.
    arrivals = arrival_states()
    stop, parking = (1, 2), (5, 3)
    visited = arrivals - {stop}
    assert {c for c, _ in visited} == set(range(25)) - field_grid.HOUSE_CELLS
    state = (2, 0)  # Cannot U-turn directly onto B1.
    known, served = {parking: {'parking'}}, {(23, 2)}
    for _ in range(2 * len(arrivals)):
        visited.add(state)
        if state == stop:
            known[state] = {'bus_stop'}
            served.add(state)
        if state == parking and len(served) == 2:
            return
        d = next_heading(state, known, visited, served)
        assert d is not None and (d - state[1]) % 4 != 2
        state = step(state[0], d), d
    pytest.fail('second stop and parking not reached')


def test_known_service_precedes_new_cell_then_new_heading():
    state = (12, 0)
    visited = {state, (13, 2)}
    bus, parking = (2, 3), (14, 0)
    known = {bus: {'bus_stop'}, parking: {'parking'}}
    assert next_heading(state, known, visited, set()) == 3  # Bus, not nearer frontier.
    assert next_heading(state, known, visited, {bus}) == 1  # New cell, not (13, east).
    assert next_heading(state, known, visited, {bus, (1, 0)}) == 0  # Parking.


@pytest.mark.parametrize(('sign', 'required'), [('straight', 0), ('right', 1), ('left', 3)])
def test_blocked_mandatory_exit_does_not_authorize_another_turn(sign, required):
    state = (12, 0)
    rules = {state: {sign}}
    blocked = {(12, required)}
    assert next_heading(state, rules, {state}, set(), blocked_edges=blocked) is None
    blocked.clear()
    assert next_heading(state, rules, {state}, set(), blocked_edges=blocked) == required


def test_blocked_straight_uses_only_permitted_alternative():
    state = (12, 0)
    rules = {state: {'no_right'}}
    assert next_heading(state, rules, {state}, set(), {(12, 0)}) == 3
    assert next_heading(state, rules, {state}, set(), {(12, 0), (12, 3)}) is None


def test_blocked_edge_is_directional_and_checked_beyond_first_step():
    blocked = {(13, 0)}
    assert straight_run(13, 0, {}, set(), set(), blocked) == [13]
    assert straight_run(11, 0, {}, set(), set(), blocked) == [11, 12, 13]
    assert straight_run(14, 2, {}, set(), set(), blocked) == [14, 13, 12, 11, 10]
    known = {(19, 1): {'bus_stop'}}
    assert next_heading((12, 0), known, set(), set()) == 0
    assert next_heading((12, 0), known, set(), set(), blocked) == 3
    assert blocked == {(13, 0)}


def test_unreachable_stop_does_not_keep_searching_a_covered_loop():
    state, stop = (12, 0), (14, 0)
    visited = arrival_states() - {stop}
    known = {stop: {'bus_stop'}}
    assert next_heading(state, known, visited, set(), {(13, 0)}) is None
    assert next_heading(state, known, visited, set(), set()) == 0


def test_legacy_cell_visits_still_mean_fully_explored():
    cells = set(range(25)) - field_grid.HOUSE_CELLS
    assert next_heading((12, 0), {}, cells, set()) is None
    # B3 is known westbound only; its eastbound approach still needs a visit.
    mixed = (cells - {11}) | {(11, 2)}
    assert next_heading((10, 0), {}, mixed, set()) == 0


def test_confirm_distinct_camera_frames_on_approach():
    pose=lane(GRID,0,0,.05)
    packet=camera_frame(pose,(1.6,-.8),'bus_stop')
    mission=Mission(GRID,'right')
    for stamp in [1,1]:
        mission.observe(pose,packet,stamp)
    assert not mission.known
    assert not next(iter(mission.observed.values()))['confirmed']
    mission.observe(pose,packet,2)
    assert mission.known[(1,0)]=={'bus_stop'}
    marker, = mission.observed.values()
    assert (marker['x'],marker['y']) == pytest.approx((1.6,-.8))
    assert marker['label']=='bus_stop' and marker['confirmed']


B2_SITES = [
    # Web side, corner in cell units, service road, Python heading, turn junction.
    (0, (2,1), 1, 0, 2),   # top: NE, B1 east -> C1
    (1, (2,2), 7, 1, 12),  # right: SE, C2 south -> C3
    (2, (1,2), 11, 2, 10), # bottom: SW, B3 west -> A3
    (3, (1,1), 5, 3, 0),   # left: NW, A2 north -> A1
]


@pytest.mark.parametrize('side,corner,road,h,junction', B2_SITES)
@pytest.mark.parametrize('house', [6,8,16,18])
@pytest.mark.parametrize('grid_yaw', [0., 1.17])
def test_two_frames_confirm_only_the_downstream_corner_on_its_wall_road(
        side, corner, road, h, junction, house, grid_yaw):
    g=dict(x=2.,y=-1.,yaw=grid_yaw)
    u, v = corner[0]+house%5-1, corner[1]+house//5-1
    road += house-6
    junction += house-6
    assert corner_site(house, side) == (u, v, road, h)
    xy = field_grid.world(g, .8*u, .8*v)
    pose = field_grid.small_cell_center(g, road, h)
    pose['yaw'] += .07
    for label, applies_at in [('bus_stop',road), ('right',junction)]:
        m = Mission(g,'right',camera_forward=.08)
        packet = camera_frame(pose,xy,label,camera_forward=.08)
        m.observe(pose,packet,1.)
        assert not m.known
        assert not m.routing_snapshot()
        m.observe(pose,packet,2.)
        marker, = m.observed.values()
        assert marker['id'] == f'{house}:{side}:1:{h}'
        assert (marker['house'],marker['side'],marker['slot']) == (house,side,1)
        assert (marker['x'],marker['y']) == pytest.approx(xy)
        assert marker['yaw'] == pytest.approx(grid_yaw-h*math.pi/2)
        assert (marker['cell'],marker['heading'],marker['applies_at']) == (road,h,applies_at)
        assert marker['unique'] and marker['confirmed']
        assert m.routing_snapshot() == {(applies_at,h):{label}}


@pytest.mark.parametrize('side,corner,road,h,junction', B2_SITES)
def test_camera_rejects_the_same_corner_seen_in_reverse(side,corner,road,h,junction):
    g=dict(x=-.4,y=.8,yaw=-.91)
    u, v = (s*.8 for s in corner)
    du, dv = ((1,0),(0,1),(-1,0),(0,-1))[h]
    # Beyond the corner on the road side of the wall, looking back at it.
    x,y=field_grid.world(g,u+.7*du+.2*dv,v+.7*dv-.2*du)
    pose=dict(x=x,y=y,yaw=g['yaw']-((h+2)%4)*math.pi/2)
    packet=camera_frame(pose,field_grid.world(g,u,v),'right')
    m=Mission(g,'right')
    for stamp in (1.,2.):
        m.observe(pose,packet,stamp)
    assert not m.observed and not m.routing_snapshot()


def test_matching_bbox_behind_the_wall_does_not_create_a_sign():
    pose=dict(x=.6,y=-.92,yaw=0.)  # A2, behind the extension of B2's top wall.
    packet=camera_frame(pose,(1.6,-.8),'parking')
    m=Mission(GRID,'right')
    for stamp in (1.,2.):
        m.observe(pose,packet,stamp)
    assert not m.observed and not m.routing_snapshot()


def test_old_b5_eastbound_observation_cannot_create_a_c5_turn():
    from megapolis.field_grid import world
    grid = dict(x=3.744027065880945, y=-.4341936254845661, yaw=1.0413046486335023)
    mission = Mission(grid,'down')
    pose = lane(grid,20,0,.05)
    x,y = world(grid,1.44,3.2)  # Historical interior slot, opposite viewing direction.
    angle = math.atan2(y-pose['y'],x-pose['x'])-pose['yaw']
    cx = 640*(1-math.tan(angle)/math.tan(math.radians(32)))
    depth=(x-pose['x'])*math.cos(pose['yaw'])+(y-pose['y'])*math.sin(pose['yaw'])
    mission.observe(pose,frame('left',cx,depth,1280,.8899638652801514),1.)
    assert not mission.observed and not mission.routing_snapshot()


def test_weak_direction_requires_distinct_confirming_frame():
    mission=Mission(GRID,'right')
    pose=lane(GRID,0,0,.05)
    packet=camera_frame(pose,(1.6,-.8),'right',confidence=.79)
    mission.observe(pose,packet,1.)
    mission.observe(pose,packet,1.)
    assert not mission.routing_snapshot()
    assert not next(iter(mission.observed.values()))['actionable']
    mission.observe(pose,packet,2.)
    assert mission.routing_snapshot()=={(2,0):{'right'}}
    assert next(iter(mission.observed.values()))['actionable']


@pytest.mark.parametrize('label,exit_heading', [('right',1), ('straight',0), ('left',3)])
def test_second_reliable_frame_routes_mandatory_sign_at_junction(label,exit_heading):
    pose=field_grid.small_cell_center(GRID,11,0)
    m=Mission(GRID,'right')
    packet=camera_frame(pose,(1.6,-2.4),label,confidence=.85)
    m.observe(pose,packet,1.)
    sign,=m.observed.values()
    assert sign['unique'] and not sign['actionable'] and not sign['confirmed']
    assert not m.known and not m.routing_snapshot()
    m.observe(pose,packet,2.)
    sign,=m.observed.values()
    assert sign['confirmed'] and sign['actionable']
    assert m.known == m.routing_snapshot() == {(12,0):{label}}
    assert next_heading((12,0),m.routing_snapshot(),set(),set())==exit_heading


@pytest.mark.parametrize('confidence', [.89, .90834])
def test_c1_right_confirms_after_two_mapped_frames_without_strict_quality(confidence):
    pose=lane(GRID,0,0,.05)
    pose['yaw']=-.32
    m=Mission(GRID,'right')
    packet=camera_frame(pose,(1.6,-.8),'right',confidence=confidence)
    m.observe(pose,packet,1.)
    sign,=m.observed.values()
    assert sign['id']=='6:0:1:0' and (sign['cell'],sign['applies_at'])==(1,2)
    assert not sign['unique'] and not sign['confirmed'] and not m.known
    assert not sign['actionable'] and not m.routing_snapshot()
    m.observe(pose,packet,2.)
    sign,=m.observed.values()
    assert not sign['unique'] and sign['confirmed'] and sign['actionable']
    assert m.known == m.routing_snapshot() == {(2,0):{'right'}}
    assert next_heading((2,0),m.routing_snapshot(),set(),set()) == 1


def test_real_mapped_right_sign_routes_after_two_frames_even_when_fit_is_loose():
    # This is the live A1 frame that previously appeared as "Только
    # наблюдение": the sign has a valid B2 mount, but its apparent size does
    # not pass the old secondary rule-fit gate.
    grid = dict(x=1.1082957671299267, y=-1.9206313130500812,
                yaw=-2.804846593312592)
    pose = dict(x=.34374427630274096, y=-1.5525810204623318,
                yaw=grid['yaw'])
    packet = dict(image=dict(width=1280, height=720), detections=[dict(
        label='right', confidence=.898, bbox=dict(x=664, y=259, width=156, height=158))])
    mission = Mission(grid, 'right')
    mission.observe(pose, packet, 1.)
    sign, = mission.observed.values()
    assert sign['house'] == 6 and sign['applies_at'] == 2
    assert not sign['rule_fit'] and not sign['actionable'] and not sign['confirmed']
    assert not mission.known and not mission.routing_snapshot()
    mission.observe(pose, packet, 2.)
    sign, = mission.observed.values()
    assert not sign['rule_fit'] and not sign['unique']
    assert sign['confirmed'] and sign['actionable']
    assert mission.routing_snapshot() == {(2, 0): {'right'}}


def test_two_frames_confirm_replacement_candidate_but_confirmed_label_persists():
    pose=lane(GRID,0,0,.05)
    m=Mission(GRID,'right')
    right=camera_frame(pose,(1.6,-.8),'right')
    straight=camera_frame(pose,(1.6,-.8),'straight',confidence=.70)
    m.observe(pose,straight,1.)
    m.observe(pose,right,2.)
    assert not m.known and not m.routing_snapshot()
    m.observe(pose,right,2.5)
    for stamp in (3.,3.,4.):
        m.observe(pose,straight,stamp)
        sign,=m.observed.values()
        assert sign['label']=='right' and sign['actionable'] and sign['confirmed']
        assert m.routing_snapshot()=={(2,0):{'right'}}
    assert m.routing_snapshot()==m.known=={(2,0):{'right'}}


def test_loose_size_winner_confirms_distant_corner_after_two_mapped_frames():
    pose=dict(x=.4,y=-.8,yaw=0.)
    # Collinear mounts at 1.2 and 2.8 m. The distant mount passes the
    # relative depth gate, but is 0.6 m from the measured face.
    m=Mission(GRID,'right')
    for stamp in (1.,2.):
        m.observe(pose,frame('right',320,2.2,confidence=.99),stamp)
        if stamp == 1.:
            assert not m.known and not m.routing_snapshot()
    sign, = m.observed.values()
    assert sign['house'] == 8 and (sign['x'], sign['y']) == pytest.approx((3.2, -.8))
    assert not sign['rule_fit'] and not sign['unique']
    assert sign['confirmed'] and sign['actionable']
    assert m.known == m.routing_snapshot() == {(4,0):{'right'}}


@pytest.mark.parametrize('reverse_order', [False, True])
@pytest.mark.parametrize('near_label,far_label', [('straight', 'left'), ('left', 'straight')])
def test_live_a1_boxes_place_big_on_b2_and_small_on_d2(near_label, far_label, reverse_order):
    grid = dict(x=1.1082957671299267, y=-1.9206313130500812, yaw=-2.804846593312592)
    pose = dict(x=.34374427630274096, y=-1.5525810204623318, yaw=grid['yaw'])
    boxes = [dict(label=near_label, confidence=.89, bbox=dict(x=664, y=259, width=156, height=158)),
             dict(label=far_label, confidence=.659, bbox=dict(x=530, y=292, width=57, height=59))]
    m = Mission(grid, 'right')
    packet = dict(image=dict(width=1280, height=720),
                  detections=boxes[::-1] if reverse_order else boxes)
    m.observe(pose, packet, 1.)
    m.observe(pose, packet, 1.)  # A retry of the same frame cannot confirm either sign.
    assert set(m.observed) == {'6:0:1:0', '8:0:1:0'}
    for house, label, u in ((6, near_label, 1.6), (8, far_label, 3.2)):
        marker = m.observed[f'{house}:0:1:0']
        assert marker['label'] == label
        assert marker['unique'] and not marker['confirmed'] and not marker['actionable']
        assert (marker['x'], marker['y']) == pytest.approx(field_grid.world(grid, u, .8))
    assert not m.routing_snapshot()
    packet['detections'].reverse()
    m.observe(pose, packet, 2.)
    assert all(s['confirmed'] and s['actionable'] for s in m.observed.values())
    assert m.known == m.routing_snapshot() == {(2, 0): {near_label}, (4, 0): {far_label}}


@pytest.mark.parametrize('h,start,near,far', [
    (0, (.6, .6), 6, 8), (1, (1.8, .6), 6, 16),
    (2, (3.4, 1.8), 8, 6), (3, (.6, 3.4), 16, 6),
])
def test_relative_printed_height_corrects_absolute_size_choice_on_rotated_field(h, start, near, far):
    grid = dict(x=-1.2, y=2.1, yaw=.87)
    x, y = field_grid.world(grid, *start)
    pose = dict(x=x, y=y, yaw=grid['yaw']-h*math.pi/2)
    boxes = []
    for house, label in ((near, 'obstacle'), (far, 'parking')):
        u, v, _, _ = corner_site(house, h)
        p = camera_frame(pose, field_grid.world(grid, .8*u, .8*v), label)
        obj, = p['detections']
        box = obj['bbox']
        for offset, extent in (('x', 'width'), ('y', 'height')):
            center = box[offset]+box[extent]/2
            box[extent] /= .55
            box[offset] = center-box[extent]/2
        boxes.append(obj)
    # The nearer obstacle is shorter in pixels; the far sign on its own
    # actually fits the near corner better under the nominal size model.
    assert boxes[0]['bbox']['height'] < boxes[1]['bbox']['height']
    m = Mission(grid, 'right')
    m.observe(pose, dict(image=p['image'], detections=[boxes[1]]), 1.)
    assert {s['house'] for s in m.observed.values()} == {near}
    m = Mission(grid, 'right')
    m.observe(pose, dict(image=p['image'], detections=boxes), 1.)
    assert {s['house']: s['label'] for s in m.observed.values()} == {near:'obstacle', far:'parking'}
    assert not m.routing_snapshot()


def test_straddling_centreline_does_not_hide_right_side_mount():
    pose = dict(x=1.08, y=-.38, yaw=0.)  # 2 cm past the centre of B1.
    m = Mission(GRID, 'right')
    m.observe(pose, camera_frame(pose, (3.2, -.8), 'right'), 1.)
    assert set(m.observed) == {'8:0:1:0'}


def test_straddling_centreline_does_not_admit_sign_from_different_row():
    pose = dict(x=1.08, y=-.38, yaw=-.32)
    m = Mission(GRID, 'right')
    m.observe(pose, camera_frame(pose, (3.2, -2.4), 'right'), 1.)
    assert not m.observed and not m.routing_snapshot()


def test_loosely_consistent_mapped_pair_confirms_after_two_frames_without_unique_gate():
    pose = dict(x=.6, y=-.6, yaw=0.)
    # Correct ordering but relative depth ratio 2.2, not the expected 2.6.
    packet = frame('straight', 365, .65, confidence=.99)
    packet['detections'] += frame('left', 305, 1.43, confidence=.99)['detections']
    m = Mission(GRID, 'right')
    for stamp in (1., 2.):
        m.observe(pose, packet, stamp)
        if stamp == 1.:
            assert not m.known and not m.routing_snapshot()
    assert set(m.observed) == {'6:0:1:0', '8:0:1:0'}
    assert not any(s['unique'] for s in m.observed.values())
    assert all(s['confirmed'] and s['actionable'] for s in m.observed.values())
    assert m.known == m.routing_snapshot() == {(2,0):{'straight'}, (4,0):{'left'}}


def test_two_conflicting_labels_at_one_corner_cannot_authorize_either_turn():
    pose = lane(GRID, 0, 0, .05)
    m = Mission(GRID, 'right')
    packet = camera_frame(pose, (1.6, -.8), 'left')
    packet['detections'] += camera_frame(pose, (1.6, -.8), 'right')['detections']
    m.observe(pose, packet, 1.)
    packet['detections'].reverse()
    m.observe(pose, packet, 2.)
    assert not m.observed and not m.votes and not m.routing_snapshot()


def test_same_bearing_different_sizes_control_different_intersections_after_confirmation():
    pose=dict(x=.4,y=-.8,yaw=0.)
    for width in (640,1280):
        for depth,mount,intersection in ((1.2,1,2),(2.8,3,4)):
            mission=Mission(GRID,'right')
            mission.observe(pose,frame('right',width/2,depth,width),1.)
            marker,=mission.observed.values()
            assert marker['cell']==mount and math.isclose(marker['range_m'],depth)
            assert not marker['confirmed'] and not marker['actionable']
            assert not mission.known and not mission.routing_snapshot()
            mission.observe(pose,frame('right',width/2,depth,width),2.)
            assert mission.routing_snapshot()=={(intersection,0):{'right'}}
            if mount==3:
                assert next_heading((2,0),mission.routing_snapshot(),{(2,0)},set())==0


def test_two_plausible_downstream_corners_are_not_disambiguated_by_heading_alone():
    pose=dict(x=.15,y=-.16,yaw=-.54)
    depths, bearings = [], []
    for x, road in ((1.6,1),(3.2,3)):
        target=(x,-.8)
        m=Mission(GRID,'right')
        m.observe(pose,camera_frame(pose,target,'right'),1.)
        marker, = m.observed.values()
        assert marker['cell'] == road
        dx, dy = x-pose['x'], target[1]-pose['y']
        depths.append(dx*math.cos(pose['yaw'])+dy*math.sin(pose['yaw']))
        bearings.append(math.atan2(dy,dx)-pose['yaw'])
    # Midpoint in the matcher's angular / log-depth space: both candidates
    # pass the individual gates, neither wins the required score margin.
    assert abs(bearings[1]-bearings[0])/2 < .18
    assert math.log(depths[1]/depths[0])/2 < .32
    cx=320*(1-math.tan(sum(bearings)/2)/math.tan(math.radians(32)))
    packet=frame('right',cx,math.sqrt(math.prod(depths)))
    m=Mission(GRID,'right')
    for stamp in (1.,2.):
        m.observe(pose,packet,stamp)
    assert not m.observed and not m.routing_snapshot()


def test_incompatible_depth_clipped_or_missing_boxes_do_not_place_even_on_repeat():
    pose=dict(x=.4,y=-.8,yaw=0.)
    bad_depth=frame('right',320,math.sqrt(1.2*2.8))
    clipped=frame('right',320,2.8)
    clipped['detections'][0]['bbox']['y']=0
    missing=frame('right',320,2.8)
    del missing['detections'][0]['bbox']
    for packet in (bad_depth,clipped,missing,frame('right',320,12)):
        mission=Mission(GRID,'right')
        for stamp in (1.,2.):
            mission.observe(pose,packet,stamp)
        assert not mission.observed and not mission.routing_snapshot()
