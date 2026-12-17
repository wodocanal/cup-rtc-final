"""Rigid field coordinates: u right, v down on the competition diagram."""
import math

CELL = 0.8
SUBCELL = CELL / 2.0
LANE_OFFSET = SUBCELL / 2.0
LANE_PROBE_RADIUS = .01
TURN_EXIT_GRACE_M = .30
HOUSE_CELLS = {6, 8, 16, 18}
FIELD_SIZE = CELL * 5
FIELD_BORDER = .025
MISSION_CENTER_LIMIT = .30
# Field nav2.yaml rectangle and Costmap2DROS's 1 cm per-coordinate padding.
_BODY_X = .125 + .010
_BODY_Y = .130 + .010
# Nominal pivot placement is independent of Nav2's goal acceptance radius.
_SPIN_INSET = FIELD_BORDER + math.hypot(_BODY_X, _BODY_Y)
_PIVOT_INSET = _SPIN_INSET + .035 + .003


def fit(points):
    if not isinstance(points, list) or len(points) != 3:
        raise ValueError('Select three landmarks')
    a, b, c = [(float(p['x']), float(p['y'])) for p in points]
    if not all(math.isfinite(v) for p in (a, b, c) for v in p):
        raise ValueError('Invalid landmark')
    dx, dy = b[0]-a[0], b[1]-a[1]
    angle = math.atan2(dy, dx) + math.pi/4
    co, si = math.cos(angle), math.sin(angle)
    grid = {'x': a[0]-CELL*(co+si), 'y': a[1]-CELL*(si-co), 'yaw': angle}
    # B2 upper-left, D4 lower-right, D2 upper-right.
    grid['error_m'] = max(math.dist(p, world(grid, u, v)) for p, u, v in
                          [(b, 3.2, 3.2), (c, 3.2, .8)])
    if grid['error_m'] > .12:
        raise ValueError(f'Ошибка ориентиров {grid["error_m"]*100:.0f} см (допуск 12 см)')
    return grid


def world(g, u, v):
    co, si = math.cos(g['yaw']), math.sin(g['yaw'])
    return g['x']+co*u+si*v, g['y']+si*u-co*v


def _field_xy(g, p):
    dx, dy = p['x']-g['x'], p['y']-g['y']
    c, s = math.cos(g['yaw']), math.sin(g['yaw'])
    return dx*c+dy*s, dx*s-dy*c


def planned_pivot(g, cell, p):
    """Inset only a junction stopping point; never change the travel lane or yaw."""
    col, row = cell % 5, cell // 5
    if col % 2 or row % 2 or (col == 2 and row == 2):
        return p
    u, v = _field_xy(g, p)
    def inset(x):
        return min(FIELD_SIZE-_PIVOT_INSET, max(_PIVOT_INSET, x))
    if (u, v) == (inset(u), inset(v)):
        return p
    x, y = world(g, inset(u), inset(v))
    return dict(p, x=x, y=y)


def pivot_edge_clear(g, p, delta):
    """Exact outer-edge envelope over the signed yaw arc, not just its ends."""
    u, v = _field_xy(g, p)
    a = p['yaw']-g['yaw']
    lo, hi = sorted((a, a+delta))

    def extent(x, y):
        # Support of a rectangle: x*abs(cos)+y*abs(sin). Its interior maxima
        # occur when a corner points along the field axis.
        peak = math.atan2(y, x)
        for phase in (-peak, peak):
            if phase + math.ceil((lo-phase)/math.pi)*math.pi <= hi:
                return math.hypot(x, y)
        return max(x*abs(math.cos(t))+y*abs(math.sin(t)) for t in (lo, hi))

    return (min(u, FIELD_SIZE-u) > FIELD_BORDER+extent(_BODY_X, _BODY_Y)
            and min(v, FIELD_SIZE-v) > FIELD_BORDER+extent(_BODY_Y, _BODY_X))


def forward_pivot_nudge(g, p):
    """Shortest straight forward advance to the inset box, or None (no steering)."""
    u, v = _field_xy(g, p)
    a = p['yaw']-g['yaw']
    inset = _SPIN_INSET + .015  # DriveOnHeading has no XY goal-checker tolerance.
    low, high = 0., .06
    for at, velocity in ((u, math.cos(a)), (v, -math.sin(a))):
        if abs(velocity) < 1e-9:
            if not inset <= at <= FIELD_SIZE-inset:
                return None
        else:
            enter, leave = sorted(((inset-at)/velocity, (FIELD_SIZE-inset-at)/velocity))
            low, high = max(low, enter), min(high, leave)
    return low if 0 < low <= high else None


def start(g, direction):
    if direction not in ('right', 'down'):
        raise ValueError('Choose A1 direction')
    return small_cell_center(g, 0, 0 if direction == 'right' else 1, along=SUBCELL/2)


def anchor(pose, direction):
    yaw = pose['yaw'] + (math.pi/2 if direction == 'down' else 0)
    g = {'x': 0., 'y': 0., 'yaw': yaw}
    offset = start(g, direction)
    return dict(g, x=pose['x']-offset['x'], y=pose['y']-offset['y'],
                method='start', direction=direction)


def locate(g, p, previous=None, *, outside_margin=0.):
    dx, dy = p['x']-g['x'], p['y']-g['y']
    co, si = math.cos(g['yaw']), math.sin(g['yaw'])
    u, v = dx*co+dy*si, dx*si-dy*co
    if not (0 <= u < 4 and 0 <= v < 4):
        distance = math.hypot(max(0., -u, u-FIELD_SIZE), max(0., -v, v-FIELD_SIZE))
        if not outside_margin or not distance <= outside_margin+1e-9:
            return {'outside': True}
        # Use the nearest edge cell only for route bookkeeping. Do not move TF or goals.
        hi = math.nextafter(FIELD_SIZE, 0.)
        u, v = min(hi, max(0., u)), min(hi, max(0., v))
    indices = [int(u/CELL), int(v/CELL)]
    if previous:
        for i, (value, old) in enumerate(zip((u, v), previous)):
            if old*CELL-.025 <= value < (old+1)*CELL+.025:
                indices[i] = old
    col, row = indices
    h = (g['yaw']-p['yaw']) % math.tau
    d = int(h/(math.pi/2)+.5) % 4
    edge = [(col+1)*CELL-u, (row+1)*CELL-v, u-col*CELL, v-row*CELL][d]
    small_col = min(1, max(0, int((u - col*CELL) / SUBCELL)))
    small_row = min(1, max(0, int((v - row*CELL) / SUBCELL)))
    return {'cell': f'{chr(65+col)}{row+1}', 'indices': indices,
            'small_cell': [small_col, small_row],
            'small_cell_name': f'{chr(65+col)}{row+1}.{small_col+1}{small_row+1}',
            'heading': ['→','↓','←','↑'][d], 'edge_m': max(0., edge)}


def in_oncoming_lane(g, pose, cell, heading):
    """The entire 2 cm centre disc must cross the axis of a straight street."""
    col, row = cell % 5, cell // 5
    if col % 2 == row % 2:
        return False  # Intersections have no single lane axis.
    cx, cy = world(g, (col + .5)*CELL, (row + .5)*CELL)
    yaw = g['yaw'] - heading * math.pi/2
    left = -(pose['x']-cx)*math.sin(yaw) + (pose['y']-cy)*math.cos(yaw)
    return left > LANE_PROBE_RADIUS + 1e-9


def oncoming_violation(g, pose, actual, heading, turn_cell=None):
    """Check the outgoing lane; pass the turn origin only for a heading change."""
    if not in_oncoming_lane(g, pose, actual, heading):
        return False
    if turn_cell is None:
        return True

    col, row = actual % 5, actual // 5
    step_u, step_v = ((1, 0), (0, 1), (-1, 0), (0, -1))[heading]
    if col % 2 != abs(step_u):
        return True  # Not a street along the outgoing axis.
    origin = turn_cell % 5, turn_cell // 5
    # A road U-turn uses that road; a junction turn uses its outgoing neighbour.
    if origin not in ((col, row), (col - step_u, row - step_v)):
        return True

    entry_x, entry_y = world(g, (col + .5 - .5*step_u)*CELL,
                             (row + .5 - .5*step_v)*CELL)
    yaw = g['yaw'] - heading * math.pi/2
    depth = (pose['x'] - entry_x)*math.cos(yaw) + (pose['y'] - entry_y)*math.sin(yaw)
    return not (-1e-9 <= depth <= TURN_EXIT_GRACE_M + 1e-9)


def fully_inside(g, pose, cell, heading, *,
                 half_length=0.14, half_width=0.14,
                 yaw_tolerance=math.radians(30.0)):
    """Return whether the rover footprint fits in a large 0.8 m cell.

    Nav2 still receives a center pose, but the field mission accepts any pose
    whose rotated rectangular footprint remains inside the selected cell.
    """
    dx, dy = pose['x'] - g['x'], pose['y'] - g['y']
    co, si = math.cos(g['yaw']), math.sin(g['yaw'])
    u, v = dx*co + dy*si, dx*si - dy*co
    col, row = cell % 5, cell // 5
    local_yaw = math.remainder(pose['yaw'] - (g['yaw'] - heading*math.pi/2), math.tau)
    if abs(local_yaw) > yaw_tolerance:
        return False
    field_yaw = pose['yaw'] - g['yaw']
    c, s = abs(math.cos(field_yaw)), abs(math.sin(field_yaw))
    extent_u = half_length*c + half_width*s
    extent_v = half_length*s + half_width*c
    return (col*CELL + extent_u <= u <= (col+1)*CELL - extent_u
            and row*CELL + extent_v <= v <= (row+1)*CELL - extent_v)


def is_forbidden_local(u, v, boundary=FIELD_BORDER):
    """Only the field edge is synthetic; houses are road-graph landmarks."""
    if not (0.0 <= u <= FIELD_SIZE and 0.0 <= v <= FIELD_SIZE):
        return False
    return (u < boundary or v < boundary
            or u > FIELD_SIZE-boundary or v > FIELD_SIZE-boundary)


def planner_geometry(g):
    # Optional trailing house IDs would enable polygon collisions in LaneSegment.
    return [g['x'], g['y'], g['yaw'], CELL, FIELD_SIZE, FIELD_BORDER]


def small_cell_center(g, cell, heading, along=-LANE_OFFSET):
    """Centerline pose in one of the two directional small-cell lanes."""
    dx, dy = ((1, 0), (0, 1), (-1, 0), (0, -1))[heading]
    u = (cell % 5 + .5) * CELL - dy * LANE_OFFSET + dx*along
    v = (cell // 5 + .5) * CELL + dx * LANE_OFFSET + dy*along
    x, y = world(g, u, v)
    return {'x': x, 'y': y, 'yaw': g['yaw'] - heading*math.pi/2}


def route_small_cell_center(g, small_cell, heading):
    """Pose at the geometric centre of a 40 cm editor cell."""
    col, row = small_cell % 10, small_cell // 10
    x, y = world(g, (col + .5) * SUBCELL, (row + .5) * SUBCELL)
    return {'x': x, 'y': y, 'yaw': g['yaw'] - heading * math.pi / 2}


def turn_guides(g, cell, incoming, outgoing):
    delta = (outgoing - incoming) % 4
    if not delta:
        return []
    if delta != 3:
        return [small_cell_center(g, cell, outgoing, LANE_OFFSET if delta == 1 else -LANE_OFFSET)]
    # Align inside the intersection, then merge gradually into the outgoing
    # lane. Do not demand a full-body pivot at the outside curb.
    def guide(along, right):
        p = small_cell_center(g, cell, outgoing, along)
        left = LANE_OFFSET - right
        return dict(x=p['x'] - left*math.sin(p['yaw']),
                    y=p['y'] + left*math.cos(p['yaw']), yaw=p['yaw'])
    return [guide(-.04, .08), guide(.20, .10)]
