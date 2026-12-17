import math
import pytest
from megapolis import field_grid as grid
from megapolis.field_mission import lane


@pytest.mark.parametrize('direction', ['right','down'])
@pytest.mark.parametrize('yaw', [-2.8, 0, 1.7])
def test_start_anchor_round_trip(direction, yaw):
    pose = dict(x=-1.2, y=3.4, yaw=yaw)
    g = grid.anchor(pose, direction)
    assert grid.start(g, direction) == pytest.approx(pose)
    assert grid.locate(g, pose)['cell'] == 'A1'


@pytest.mark.parametrize('yaw', [0, .76, -2.7])
def test_rotated_field(yaw):
    source = dict(x=3, y=-4, yaw=yaw)
    def landmark(u, v):
        x, y = grid.world(source, u, v)
        return dict(x=x, y=y)
    points = [landmark(.8,.8), landmark(3.2,3.2), landmark(3.2,.8)]
    fitted = grid.fit(points)
    assert fitted['error_m'] < 1e-8
    for direction, arrow, u, subcell in [('right','→',.60,[1,1]), ('down','↓',.20,[0,1])]:
        pose = grid.start(fitted, direction)
        loc = grid.locate(fitted, pose)
        assert (pose['x'],pose['y']) == pytest.approx(grid.world(source,u,.60))
        assert loc['small_cell'] == subcell
        assert (loc['cell'], loc['heading']) == ('A1', arrow)
        assert loc['edge_m'] == pytest.approx(.20)
    assert grid.locate(fitted, dict(**landmark(.81,.4), yaw=yaw), [0,0])['cell'] == 'A1'
    assert grid.locate(fitted, dict(**landmark(.84,.4), yaw=yaw), [0,0])['cell'] == 'B1'
    assert grid.locate(fitted, dict(**landmark(4.1,2), yaw=yaw))['outside']
    with pytest.raises(ValueError):
        grid.fit(points[:2] + [landmark(.8,3.2)])


def test_large_cell_reports_two_by_two_subcell():
    pose = lane({'x': 0., 'y': 0., 'yaw': 0.}, 0, 0, 0.0)
    located = grid.locate({'x': 0., 'y': 0., 'yaw': 0.}, pose)
    assert located['cell'] == 'A1'
    assert located['small_cell'] == [1, 1]
    assert located['small_cell_name'] == 'A1.22'


def test_large_cell_acceptance_uses_footprint_and_thirty_degree_heading():
    g = {'x': 0., 'y': 0., 'yaw': 0.}
    center = lane(g, 0, 0, 0.0)
    assert grid.fully_inside(g, center, 0, 0)
    accepted = dict(center, x=center['x'] + .18, yaw=math.radians(29))
    assert grid.fully_inside(g, accepted, 0, 0)
    rejected_position = dict(center, x=center['x'] + .27)
    assert not grid.fully_inside(g, rejected_position, 0, 0)
    rejected_heading = dict(center, yaw=math.radians(31))
    assert not grid.fully_inside(g, rejected_heading, 0, 0)


def test_keepout_mask_and_planner_only_enforce_field_boundary():
    assert grid.is_forbidden_local(.02, 2.0)
    assert not grid.is_forbidden_local(.05, 2.0)
    assert grid.is_forbidden_local(3.99, 2.0)
    for house in grid.HOUSE_CELLS:
        assert not grid.is_forbidden_local((house % 5 + .5)*grid.CELL, (house // 5 + .5)*grid.CELL)
    assert grid.planner_geometry(dict(x=8., y=-3., yaw=2.59)) == [8., -3., 2.59, .8, 4., .025]
    assert not grid.is_forbidden_local(.4, .4)
    assert not grid.is_forbidden_local(2.0, 2.0)
    assert not grid.is_forbidden_local(-.1, 2.0)


def test_mission_center_margin_is_radial_and_does_not_change_display_pose():
    g = dict(x=8., y=-3., yaw=2.59)
    for u, v, cell in [(-.30, 1.2, 'A2'), (4.29, 2., 'E3'), (-.21, -.21, 'A1'),
                       (-.22, -.22, None), (1., 4.301, None)]:
        x, y = grid.world(g, u, v)
        p = dict(x=x, y=y, yaw=g['yaw'])
        assert grid.locate(g,p) == {'outside': True}
        assert grid.locate(g,p,outside_margin=grid.MISSION_CENTER_LIMIT).get('cell') == cell


@pytest.mark.parametrize('heading', range(4))
def test_exit_grace_ends_at_measured_depth_only_on_the_adjacent_road(heading):
    g = dict(x=2., y=-3., yaw=.71)
    street = 12 + (1, 5, -1, -5)[heading]
    for depth, violation in ((.29, False), (.31, True)):
        other = grid.small_cell_center(g, street, (heading+2) % 4, .4-depth)
        assert grid.oncoming_violation(g, other, street, heading, 12) == violation
        assert grid.oncoming_violation(g, other, street, heading)


@pytest.mark.parametrize('heading', range(4))
def test_non_square_footprint_with_vertical_and_horizontal_heading(heading):
    g = dict(x=-1., y=2., yaw=.71)
    def fits(along, right):
        du, dv = ((1, 0), (0, 1), (-1, 0), (0, -1))[heading]
        x, y = grid.world(g, 2+along*du-right*dv, 2+along*dv+right*du)
        return grid.fully_inside(g, dict(x=x, y=y, yaw=g['yaw']-heading*math.pi/2),
                                 12, heading, half_length=.20, half_width=.10)
    assert fits(.19, .29)
    assert not fits(.21, 0.)


@pytest.mark.parametrize('outgoing,right_uv,uturn_uv', [
    (0, (2.2, 2.2), (1.8, 2.2)),
    (1, (1.8, 2.2), (1.8, 1.8)),
    (2, (1.8, 1.8), (2.2, 1.8)),
    (3, (2.2, 1.8), (2.2, 2.2)),
])
def test_right_and_uturn_guides_use_subcell_centres(outgoing, right_uv, uturn_uv):
    g = dict(x=8.04, y=-3.06, yaw=2.634)
    for delta, uv in ((1, right_uv), (2, uturn_uv)):
        guide, = grid.turn_guides(g, 12, (outgoing-delta) % 4, outgoing)
        assert (guide['x'], guide['y']) == pytest.approx(grid.world(g, *uv))
        assert guide['yaw'] == pytest.approx(g['yaw'] - outgoing*math.pi/2)


@pytest.mark.parametrize('incoming', range(4))
def test_left_turn_finishes_alignment_inside_intersection_before_merging(incoming):
    g = dict(x=8.04, y=-3.06, yaw=2.634)
    outgoing = (incoming-1) % 4
    stage, end = grid.turn_guides(g, 12, incoming, outgoing)
    assert stage['yaw'] == end['yaw'] == g['yaw']-outgoing*math.pi/2
    cx, cy = grid.world(g, 2., 2.)
    for p, along, right in ((stage,-.04,.08),(end,.20,.10)):
        dx,dy = p['x']-cx, p['y']-cy
        co,si = math.cos(p['yaw']),math.sin(p['yaw'])
        assert dx*co+dy*si == pytest.approx(along)
        assert dx*si-dy*co == pytest.approx(right)
        assert grid.locate(g,p)['cell'] == 'C3'
    assert grid.turn_guides(g, 12, incoming, incoming) == []
