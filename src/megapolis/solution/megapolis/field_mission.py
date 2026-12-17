"""Competition route decisions. Field axes: right, down; headings E,S,W,N."""
from collections import deque
from heapq import heappop, heappush
from itertools import count
import math
from typing import NamedTuple

from . import field_grid
from .field_grid import world

V = ((1,0),(0,1),(-1,0),(0,-1))
HOUSES = field_grid.HOUSE_CELLS
RULE = {'left':3,'right':1,'straight':0}
TURN_SIGNS = set(RULE) | {'no_left', 'no_right'}
SIGN_CONFIRMATION_WINDOW_S = 1.0
# Width and height of the printed faces, metres (Appendix B, original scale).
SIGN_SIZE = {label: (.10, .10) for label in TURN_SIGNS | {'parking'}}
SIGN_SIZE.update(bus_stop=(.0667, .10), obstacle=(.10, .0257))
LANE_OFFSET = 22/150
USUAL_PARKING = (5, 3)  # A3 -> A2, facing A1. A search hint, not a detection.
# Current competition layout: parking is always D1 and is approached from C1.
STRATEGIC_PARKING = (3, 0)
STRATEGIC_CENTER = 12
_RING_CELLS = (0, 1, 2, 3, 4, 9, 14, 19, 24, 23, 22, 21, 20, 15, 10, 5)
_RING_HEADING = {
    0: 0, 1: 0, 2: 0, 3: 0, 4: 1, 9: 1, 14: 1, 19: 1,
    24: 2, 23: 2, 22: 2, 21: 2, 20: 3, 15: 3, 10: 3, 5: 3,
}
_CENTER_APPROACHES = (
    # junction, ring arrival heading, turn into the central street
    (2, 0, 1), (14, 1, 1), (22, 2, 1), (10, 3, 1),
)
# Once the centre is reached, the same four junctions are entered from the
# centre and then exited clockwise onto the outer ring.
_CENTER_RING_EXITS = (
    # junction, heading from the centre, turn onto the ring
    (2, 3, 1), (14, 0, 1), (22, 1, 1), (10, 2, 1),
)


def cell_name(cell):
    return f'{chr(65+cell%5)}{cell//5+1}'


def corner_site(house: int, side: int) -> tuple[int, int, int, int]:
    """Return (u, v, road_cell, heading) in cell units for a web N/E/S/W wall.

    The face is visible only downstream: top -> east, right -> south,
    bottom -> west, left -> north. Thus its E/S/W/N heading index equals side.
    """
    if type(house) is not int or house not in HOUSES:
        raise ValueError('Expected a field house cell')
    if type(side) is not int or not 0 <= side < 4:
        raise ValueError('Expected wall N/E/S/W (0..3)')
    # Corner relative to NW, and road across the wall (not across the corner).
    du, dv, road_offset = ((1, 0, -5), (1, 1, 1), (0, 1, 5), (0, 0, -1))[side]
    return house%5 + du, house//5 + dv, house + road_offset, side


def step(cell, heading):
    dx,dy = V[heading]
    c,r = cell%5+dx, cell//5+dy
    if 0<=c<5 and 0<=r<5 and 5*r+c not in HOUSES:
        return 5*r+c


def lane(grid, cell, heading, along):
    dx,dy=V[heading]
    x,y=world(grid,(cell%5+.5)*field_grid.CELL+dx*along-dy*LANE_OFFSET,
              (cell//5+.5)*field_grid.CELL+dy*along+dx*LANE_OFFSET)
    return dict(x=x,y=y,yaw=grid['yaw']-heading*math.pi/2)


def _service_due(state, labels, served):
    return (('bus_stop' in labels and state not in served and len(served) < 2)
            or ('parking' in labels and len(served) == 2))


def _turns(labels):
    """Return the non-reversing turns still allowed by a sign set."""
    allowed = {0, 1, 3}
    for label in labels:
        if label in RULE:
            allowed.intersection_update({RULE[label]})
        elif label == 'no_left':
            allowed.discard(3)
        elif label == 'no_right':
            allowed.discard(1)
    return allowed


def _actionable(sign, confirmed_parking):
    return bool(sign.get('mapped', False) and sign.get('confirmed', False))


def _exits(here, known, blocked):
    cell, h = here
    labels = known.get(here, ())
    for turn in (0, 1, 3):
        if turn not in _turns(labels):
            continue
        d = (h + turn) % 4
        other = step(cell, d)
        if other is None or (blocked and (cell, d) in blocked):
            continue
        yield (other, d), int(turn != 0)


def _finish_heading(state, known, served, parking, blocked):
    """Shortest whole remaining mission by cell transitions, then by turns."""
    order = count()
    queue = [(0, 0, next(order), state, frozenset(served), None)]
    seen = set()
    while queue:
        distance, turns, _, here, stops, first = heappop(queue)
        if len(stops) < 2 and 'bus_stop' in known.get(here, ()):
            stops = stops | {here}
        if (here, stops) in seen:
            continue
        seen.add((here, stops))
        if len(stops) == 2 and here in parking:
            return first
        for dest, turn in _exits(here, known, blocked):
            heappush(queue, (distance+1, turns+turn, next(order), dest, stops,
                             dest[1] if first is None else first))
    return None


def next_heading(state, known, visited, served, blocked_edges: set[tuple[int, int]] | None = None):
    """Return the first legal heading to a goal, new cell, or unseen approach.

    visited uses (cell, incoming); legacy bare cells count as fully explored.
    blocked_edges contains (departure cell, outgoing heading) for this plan only.
    Service the current state before calling. None means no reachable objective.
    """
    parking = {key for key, labels in known.items() if 'parking' in labels}
    stops = {key for key, labels in known.items() if 'bus_stop' in labels}
    if parking and len(stops | set(served)) >= 2:
        best = _finish_heading(state, known, served, parking, blocked_edges)
        if best is not None or len(served) == 2:
            return best
    queue = deque([(state, None)])
    seen = {state}
    cell_frontier = approach_frontier = None
    visited = set(visited)
    visited_cells = {item[0] if isinstance(item, tuple) else item for item in visited}
    check_a2 = (len(served) == 2 and not parking and USUAL_PARKING not in visited
                and USUAL_PARKING[0] not in visited)
    while queue:
        here, first = queue.popleft()
        cell, h = here
        labels = known.get(here, ())
        if first is not None:
            if _service_due(here, labels, served) or (check_a2 and here == USUAL_PARKING):
                return first
            if cell_frontier is None and cell not in visited_cells:
                cell_frontier = first
            if approach_frontier is None and here not in visited and cell not in visited:
                approach_frontier = first
        for dest, _ in _exits(here, known, blocked_edges):
            if dest not in seen:
                seen.add(dest)
                queue.append((dest, dest[1] if first is None else first))
    return cell_frontier if cell_frontier is not None else approach_frontier


def straight_run(first, heading, known, visited, served,
                 blocked_edges: set[tuple[int, int]] | None = None,
                 chooser=None):
    """Extend from first (entry already checked); never modify actual coverage."""
    cells = [first]
    visited = set(visited)
    while True:
        state = cells[-1], heading
        labels = known.get(state, set())
        if _service_due(state, labels, served):
            return cells
        if (len(served) == 2 and state == USUAL_PARKING and state not in visited
                and not any('parking' in values for values in known.values())):
            return cells
        visited.add(state)
        decision = (chooser(state, known, visited, served, blocked_edges)
                    if chooser is not None else
                    next_heading(state, known, visited, served, blocked_edges))
        if decision != heading:
            return cells
        next_cell = step(state[0], heading)
        if next_cell is None:
            return cells
        cells.append(next_cell)


def _path_to_targets(start, targets, known, blocked=None):
    """Return ``(distance, first_heading)`` for the shortest legal path."""
    targets = set(targets)
    if start in targets:
        return 0, None
    blocked = blocked or set()
    queue = deque([(start, None, 0)])
    seen = {start}
    while queue:
        here, first, distance = queue.popleft()
        for dest, _ in _exits(here, known, blocked):
            if dest in seen:
                continue
            first_step = dest[1] if first is None else first
            if dest in targets:
                return distance + 1, first_step
            seen.add(dest)
            queue.append((dest, first_step, distance + 1))
    return None


def _first_path(start, targets, known, blocked=None):
    """Return the first heading of the shortest legal path to any target."""
    path = _path_to_targets(start, targets, known, blocked)
    return None if path is None else path[1]


def _center_entry_targets(junction, primary, turn, known, blocked):
    """Return legal states from which ``junction`` can turn into the centre."""
    center_heading = (primary + turn) % 4
    if step(junction, center_heading) is None or (junction, center_heading) in blocked:
        return (), center_heading
    targets = []
    # Normally we arrive from the outer ring in ``primary``. If a service stop
    # was encountered on that leg, the rover may return from the opposite side
    # of the same street; that approach is legal and must not strand the run.
    for approach in (primary, (primary + 2) % 4):
        required = (center_heading - approach) % 4
        if required in _turns(known.get((junction, approach), ())):
            targets.append((junction, approach))
    return tuple(targets), center_heading


def strategic_next_heading(state, known, visited, served, *, center_checked=False,
                           blocked_edges=None):
    """Choose a competition route by sign-mount discovery, not cell coverage.

    The priority is: known unserved stops, parking after both stops, reaching
    the centre through the first legal approach, then clockwise ring discovery.
    ``visited`` remains a set of directed arrivals for compatibility with the
    existing executor; the ring uses it only as a lightweight corner-approach
    memory and never treats a different direction as inspected.
    """
    blocked_edges = blocked_edges or set()

    # A detected stop always outranks exploration. This also makes a second
    # stop discovered after the first service interrupt the ring immediately.
    stops = sorted(key for key, labels in known.items()
                   if 'bus_stop' in labels and key not in served)
    if stops:
        first = _first_path(state, stops, known, blocked_edges)
        if first is not None:
            return first

    if len(served) >= 2:
        parking = {key for key, labels in known.items() if 'parking' in labels}
        targets = parking or {STRATEGIC_PARKING}
        first = _first_path(state, targets, known, blocked_edges)
        if first is not None:
            return first

    if not center_checked:
        # Try C1, E3, C5, A3 in that order. At each candidate the turn into
        # the centre must be legal under the signs already seen there.
        candidates = []
        for priority, (junction, approach, turn) in enumerate(_CENTER_APPROACHES):
            targets, center_heading = _center_entry_targets(
                junction, approach, turn, known, blocked_edges)
            if not targets:
                continue
            path = _path_to_targets(state, targets, known, blocked_edges)
            if path is not None:
                candidates.append((path[0], priority, path[1], center_heading, targets))
        if candidates:
            _, _, first, center_heading, targets = min(candidates)
            return center_heading if state in targets else first
        first = _first_path(state, {(STRATEGIC_CENTER, h) for h in range(4)},
                            known, blocked_edges)
        if first is not None:
            return first

    # From the centre choose the first clockwise exit whose outbound turn is
    # allowed. The same ordering gives the requested C1, E3, C5, A3 priority.
    if state[0] == STRATEGIC_CENTER:
        for junction, approach, ring_turn in _CENTER_RING_EXITS:
            labels = known.get((junction, approach), ())
            if ring_turn not in _turns(labels):
                continue
            if state == (junction, approach):
                if step(junction, (approach + ring_turn) % 4) is not None:
                    return (approach + ring_turn) % 4
                continue
            first = _first_path(state, {(junction, approach)}, known, blocked_edges)
            if first is not None:
                return first

    # Continue clockwise until every directed ring approach has been sampled.
    # A sign discovered on any of these approaches is picked up by the normal
    # camera callback and will be handled by the stop/parking priorities above.
    if state[0] in _RING_HEADING:
        desired = _RING_HEADING[state[0]]
        if state[1] != desired:
            labels = known.get(state, ())
            if (desired - state[1]) % 4 in _turns(labels) and step(state[0], desired) is not None \
                    and (state[0], desired) not in blocked_edges:
                return desired
            return None
        try:
            offset = _RING_CELLS.index(state[0])
        except ValueError:
            offset = 0
        ordered = _RING_CELLS[offset:] + _RING_CELLS[:offset]
    else:
        ordered = _RING_CELLS
    for cell in ordered:
        heading = _RING_HEADING[cell]
        if (cell, heading) not in visited:
            first = _first_path(state, {(cell, heading)}, known, blocked_edges)
            if first is not None:
                return first

    # If the ring is known, finish any remaining directed approaches without
    # inventing a forbidden turn. This is the old exhaustive fallback.
    return next_heading(state, known, visited, served, blocked_edges=blocked_edges)


class _Face(NamedTuple):
    depth: float
    bearing: float


class _Corner(NamedTuple):
    house: int
    cell: int
    heading: int
    x: float
    y: float
    yaw: float
    depth: float
    bearing: float


def _face(obj, image, hfov_deg):
    box = obj.get('bbox') or {}
    try:
        width, height = float(image['width']), float(image['height'])
        bx, by, bw, bh = (float(box[k]) for k in ('x','y','width','height'))
        sw, sh = SIGN_SIZE[obj['label']]
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(width) and math.isfinite(height)
            and 1 < hfov_deg < 179 and bw >= 7 and bh >= 7 and bx > 1 and by > 1
            and bx+bw < width-1 and by+bh < height-1
            and .50 < (bw/bh)/(sw/sh) < 1.65):
        return None
    focal = width/(2*math.tan(math.radians(hfov_deg/2)))
    depth = focal*sh/bh  # Height is less sensitive than width to signs seen at an angle.
    bearing = math.atan((width/2-bx-bw/2)/focal)
    return _Face(depth, bearing)


def _facing_corners(grid, pose, camera_forward):
    """Only the forward mounts on the wall to the right of this street."""
    if field_grid.locate(grid, pose).get('outside'):
        return []
    cyaw, syaw = math.cos(pose['yaw']), math.sin(pose['yaw'])
    cam_x, cam_y = pose['x']+camera_forward*cyaw, pose['y']+camera_forward*syaw
    h=round((grid['yaw']-pose['yaw'])/(math.pi/2))%4
    yaw=grid['yaw']-h*math.pi/2
    angle_to_lane=abs(math.remainder(yaw-pose['yaw'],math.tau))
    if angle_to_lane>.55:
        return []
    candidates=[]
    for house in HOUSES:
        u, v, cell, heading = corner_site(house, h)
        x,y=world(grid, u*field_grid.CELL, v*field_grid.CELL)
        dx,dy=x-cam_x,y-cam_y
        z = dx*cyaw+dy*syaw
        # The house is on the driver's right. Reject a camera behind the wall
        # even if the bearing and depth happen to match its downstream corner.
        left = -dx*math.sin(yaw)+dy*math.cos(yaw)
        if z < .12 or not -field_grid.CELL <= left <= 1e-9:
            continue
        bearing = math.remainder(math.atan2(dy, dx)-pose['yaw'], math.tau)
        candidates.append(_Corner(house, cell, heading, x, y, yaw, z, bearing))
    return sorted(candidates, key=lambda corner: corner.depth)


def _plausible(face, corner):
    # Broad identity guardrails, not the tighter thresholds for voting or routing.
    return (abs(face.bearing-corner.bearing) < .25
            and abs(math.log(corner.depth/face.depth)) < math.log(2.5))


def _mounts(grid, pose, objects, image, hfov_deg, camera_forward):
    faces = [_face(obj, image, hfov_deg) for obj in objects]
    corners = _facing_corners(grid, pose, camera_forward)
    supported = [set() for _ in faces]
    pair_vote = False
    if len(corners) == 2:
        near, far = corners
        only_two = sum(face is not None for face in faces) == 2
        # A common depth-scale error cancels in the ratio. _face uses each
        # label's printed height, so a short obstacle is not assumed to be far.
        for i, a in enumerate(faces):
            if not a or not _plausible(a, near):
                continue
            for j, b in enumerate(faces):
                if not b or b.depth <= 1.4*a.depth or not _plausible(b, far):
                    continue
                ratio_err = abs(math.log((b.depth/a.depth)/(far.depth/near.depth)))
                if ratio_err < .25:
                    supported[i].add(near)
                    supported[j].add(far)
                    # Two complete faces and two well-separated corners: the
                    # implied scale must agree closely and both bearings fit.
                    if (only_two and far.depth/near.depth >= 1.6 and ratio_err < .12
                            and abs(a.bearing-near.bearing) < .20
                            and abs(b.bearing-far.bearing) < .20
                            and .5 < a.depth/near.depth < 2 and .5 < b.depth/far.depth < 2):
                        pair_vote = True

    for face, paired in zip(faces, supported):
        if not face or not corners or len(paired) > 1:
            yield None
            continue
        if paired:
            corner, = paired
        else:
            ranked = sorted(corners, key=lambda c: abs(math.log(c.depth/face.depth)))
            corner = ranked[0]
            if (len(ranked) > 1 and abs(math.log(ranked[1].depth/face.depth))
                    - abs(math.log(corner.depth/face.depth)) < .16):
                yield None  # Bearing alone cannot decide a physical size tie.
                continue
            if not _plausible(face, corner):
                yield None
                continue
        err = abs(corner.bearing-face.bearing)
        size_err = abs(math.log(corner.depth/face.depth))
        miss = math.hypot(corner.depth-face.depth,
                          corner.depth*math.tan(corner.bearing)-face.depth*math.tan(face.bearing))
        rule_fit = err < .18 and size_err < .32 and miss <= field_grid.CELL/2
        aligned = abs(math.remainder(corner.yaw-pose['yaw'], math.tau)) <= .30
        h = corner.heading
        yield dict(id=f'{corner.house}:{h}:1:{h}', house=corner.house, side=h, slot=1,
                   cell=corner.cell, heading=h, x=corner.x, y=corner.y, yaw=corner.yaw,
                   range_m=face.depth/math.cos(face.bearing), rule_fit=rule_fit,
                   unique=aligned and (pair_vote or (rule_fit and err < .13 and size_err < .25)))


def mount_for(grid, pose, obj, image, hfov_deg=64., camera_forward=0.):
    """Single-box version of the frame matcher; returns a real corner or None."""
    return next(_mounts(grid, pose, [obj], image, hfov_deg, camera_forward))


def _frame_observations(grid, pose, payload, hfov_deg, camera_forward):
    objects = [obj for obj in payload['detections']
               if obj.get('label') in SIGN_SIZE and .45 <= obj.get('confidence', 0.) <= 1.]
    if not objects:
        return
    by_corner = {}
    mounts = _mounts(grid, pose, objects, payload['image'], hfov_deg, camera_forward)
    for obj, mount in zip(objects, mounts):
        if mount:
            by_corner.setdefault(mount['id'], []).append((obj, mount))
    for matches in by_corner.values():
        # A corner has one face: conflicting labels in the same frame are
        # not separate votes, and detector order must not decide the rule.
        if len({obj['label'] for obj, _ in matches}) == 1:
            yield max(matches, key=lambda m: (m[1]['unique'], m[1]['rule_fit'], m[0]['confidence']))


class Mission:
    def __init__(self, grid, direction, hfov_deg=64., camera_forward=0., strategy=None):
        self.grid=grid
        self.hfov_deg, self.camera_forward = hfov_deg, camera_forward
        self.strategy = strategy
        self.center_checked = False
        self.state=(0,0 if direction=='right' else 1)
        self.known={}
        self.visited=set()
        self.served=set()
        self.votes={}
        self.last_stamp=0
        self.observed={}
        self.trace=[]
        self.waypoints=[]
        if strategy == 'corner_ring':
            # The D2 northeast mount marks parking, not a compulsory bus stop.
            self.known[STRATEGIC_PARKING] = {'parking'}
            u, v, _, _ = corner_site(8, 0)
            x, y = world(grid, u * field_grid.CELL, v * field_grid.CELL)
            self.observed['fixed:d2:e1:parking'] = dict(
                id='fixed:d2:e1:parking', house=8, side=0, slot=1,
                cell=STRATEGIC_PARKING[0], heading=STRATEGIC_PARKING[1], x=x, y=y,
                applies_at=STRATEGIC_PARKING[0],
                yaw=grid['yaw'], range_m=None, label='parking',
                confidence=1.0, stamp=0.0, confirmed=True,
                actionable=True, mapped=True, fixed=True)

    def record_position(self, pose):
        x,y=pose['x'],pose['y']
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        if self.trace and math.dist(self.trace[-1],(x,y)) < .035:
            return
        self.trace.append((x,y))

    def routing_snapshot(self, *, allow_parking=True):
        # observe() only promotes two-frame confirmations into known. Do not
        # inject display-only guesses or override an explicit scenario snapshot.
        return {key: set(labels) for key, labels in self.known.items()}

    def observe(self, pose, payload, stamp):
        if not math.isfinite(stamp) or stamp<=self.last_stamp:
            return
        self.last_stamp=stamp
        self.votes = {key: vote for key, vote in self.votes.items()
                      if 0 <= stamp-vote[1] <= SIGN_CONFIRMATION_WINDOW_S+1e-9}
        # Per-frame diagnostics retain rejected detections without changing votes.
        self.last_observation_records = [dict(index=i, estimated_sign=None,
            accepted=False, reason='unmapped_or_filtered') for i, _ in enumerate(payload['detections'])]
        records = {id(obj): record for obj, record in zip(
            payload['detections'], self.last_observation_records)}
        if self.strategy == 'corner_ring':
            # Parking is known; camera guesses must not affect mount matching
            # or suppress a real turn/stop sharing a detection frame.
            payload = dict(payload, detections=[obj for obj in payload['detections']
                                               if obj.get('label') != 'parking'])
        for obj, mount in _frame_observations(self.grid, pose, payload,
                                              self.hfov_deg, self.camera_forward):
            label = obj['label']
            record = records[id(obj)]
            record.update(estimated_sign=dict(mount, label=label), sign_id=mount['id'])
            if (self.strategy == 'corner_ring' and label == 'bus_stop'
                    and (mount['cell'], mount['heading']) == STRATEGIC_PARKING):
                record['reason'] = 'known_parking_mount'
                continue
            # Pedestals stand beside buildings, on the one-cell stretch BEFORE
            # the junction. Keep service stops and display coordinates at the mount.
            cell, h = mount['cell'], mount['heading']
            applies_at = step(cell,h) if label in TURN_SIGNS else cell
            if applies_at is None:
                record['reason'] = 'no_applicable_cell'
                continue
            key=applies_at,h
            old=self.observed.get(mount['id'], {})
            if old.get('confirmed') and old['label'] != label:
                record['reason'] = 'conflicts_with_confirmed_sign'
                continue
            previous=self.votes.get(mount['id'])
            # Matching already admits only a legal corner. Require the same
            # class there in two distinct camera timestamps, not two boxes or
            # two receptions of the same frame. Keep the bus confidence guard
            # on BOTH observations, not only the confirming one.
            eligible = label != 'bus_stop' or obj['confidence'] >= .70
            confirmed=old.get('confirmed',False) or (
                eligible and previous is not None and previous[0]==label
                and 0<stamp-previous[1]<=SIGN_CONFIRMATION_WINDOW_S+1e-9)
            if eligible:
                self.votes[mount['id']]=(label,stamp)
            else:
                self.votes.pop(mount['id'], None)
            if old.get('actionable') and old['label'] != label and not confirmed:
                record['reason'] = 'conflicts_with_actionable_sign'
                continue  # Kept for compatibility with older persisted markers.
            if confirmed:
                self.known.setdefault(key,set()).add(label)
            # A size winner can be shown at a fixed corner without meeting
            # the tighter rule-fit or unique-vote thresholds.
            strong_turn = label in RULE and (
                (mount['rule_fit'] and obj['confidence'] >= (.85 if mount['unique'] else .90))
                or (old.get('label') == label and old.get('strong_turn', False)))
            parking_evidence = label=='parking' and (
                (mount['rule_fit'] and mount['unique'] and obj['confidence'] >= .75)
                or old.get('parking_evidence', False))
            sign = dict(mount,label=label,confidence=float(obj['confidence']),stamp=stamp,
                        confirmed=confirmed,applies_at=applies_at,strong_turn=strong_turn,
                        confirmation_frames=2 if confirmed else 1,
                        confirmation_window_s=SIGN_CONFIRMATION_WINDOW_S,
                        parking_evidence=parking_evidence, mapped=True)
            confirmed_parking = any('parking' in labels for labels in self.known.values())
            sign['actionable'] = _actionable(sign, confirmed_parking)
            self.observed[mount['id']] = sign
            record.update(accepted=True, reason='mapped', estimated_sign=dict(sign))
            if label=='parking' and confirmed and not old.get('confirmed'):
                for sign in self.observed.values():
                    if sign['label']=='parking' and not sign['confirmed']:
                        sign['actionable']=False
