"""Select a lane track using the field planner as the collision oracle."""
import math
import time
from itertools import islice

from .field_grid import LANE_OFFSET, SUBCELL


def shifted(goal, left):
    if not left or goal.get('fixed_endpoint'):
        return goal
    return dict(goal, x=goal['x']-left*math.sin(goal['yaw']),
                y=goal['y']+left*math.cos(goal['yaw']),
                nominal={'x': goal['x'], 'y': goal['y']})


def _mixed(goals, offsets, can_plan):
    # A reachable point can be a dead end for the next leg. Try another
    # predecessor rather than committing greedily. Each node is expanded once.
    seen = set()
    track = []
    def visit(i):
        for j, offset in enumerate((0., *offsets)):
            if (i, j) in seen:
                continue
            p = shifted(goals[i], offset)
            if not can_plan(track[-1] if track else None, [p]):
                continue
            seen.add((i, j))
            track.append(p)
            if i+1 == len(goals):
                if can_plan(None, track[:]):
                    return track
            elif visit(i+1) is not None:
                return track
            track.pop()
        return None
    return visit(0)


def _straight_runs(goals):
    """Contiguous forward, collinear poses only; never borrow across a turn."""
    i = 0
    while i+1 < len(goals):
        p = goals[i]
        co, si = math.cos(p['yaw']), math.sin(p['yaw'])
        distances = [0.]
        for j in range(i+1, len(goals)):
            q = goals[j]
            dx, dy = q['x']-p['x'], q['y']-p['y']
            along = co*dx + si*dy
            if (abs(math.remainder(q['yaw']-p['yaw'], math.tau)) > 1e-7
                    or abs(co*dy-si*dx) > 1e-7 or along <= distances[-1]+1e-7):
                break
            distances.append(along)
        if len(distances) > 1:
            yield i, distances
        i += max(1, len(distances)-1)


def _blocked_station(goals, can_plan):
    # The full nominal request already failed. Prefixes only rank candidates:
    # a clear prefix is never dispatched, even if the costmap changes mid-search.
    good, bad = -1, len(goals)-1
    while bad-good > 1:
        mid = (good+bad)//2
        if can_plan(None, goals[:mid+1]):
            good = mid
        else:
            bad = mid
    return bad


def _nearest_windows(count, index):
    mid = max(0, min(count-1, round(index)))
    yield mid
    for step in range(1, max(mid, count-1-mid)+1):
        if mid+step < count:
            yield mid+step
        if mid-step >= 0:
            yield mid-step


def _ramp_track(goals, i, distances, begin, depth, *, end=None, merge=SUBCELL):
    """Ease out over one subcell; end=None holds the offset to the final pose."""
    ramp = SUBCELL
    p = goals[i]
    co, si = math.cos(p['yaw']), math.sin(p['yaw'])
    stations = {round(s, 9): goals[i+j] for j, s in enumerate(distances)}
    samples = [begin+n*ramp/4 for n in range(5)]
    if end is not None:
        samples.extend(end-n*merge/4 for n in range(5))
    for s in (round(v, 9) for v in samples):
        if 0 <= s < distances[-1] and s not in stations:
            stations[s] = dict(p, x=p['x']+s*co, y=p['y']+s*si)
    segment = []
    for s, q in sorted(stations.items()):
        outbound = (s-begin)/ramp
        inbound = (end-s)/merge if end is not None else math.inf
        t = max(0., min(1., outbound, inbound))
        offset = depth*t*t*(3-2*t)
        if offset > 1e-9 and not q.get('fixed_endpoint'):
            slope = depth*6*t*(1-t) / (ramp if outbound <= inbound else -merge)
            q = dict(shifted(q, offset), detour=True, yaw=q['yaw']+math.atan(slope))
        segment.append(q)
    return [*goals[:i], *segment, *goals[i+len(distances):]]


def _detours(goals, runs, lane_offset, blocked):
    blocked = 0 if blocked is None else blocked
    runs = sorted(runs, key=lambda r: max(0, r[0]-blocked, blocked-(r[0]+len(r[1])-1)))
    for i, distances in runs:
        length = distances[-1]
        first = min(length, 3*SUBCELL)
        if first < 2*SUBCELL-1e-8 or (i and first < 3*SUBCELL-1e-8):
            continue
        count = 1 + math.ceil(max(0., length-first-1e-8)/LANE_OFFSET)
        j = max(0, min(len(distances)-1, blocked-i))
        hit = (distances[j]+distances[max(0, j-1)])/2
        windows = _nearest_windows(count, (hit+1.5*SUBCELL-first)/LANE_OFFSET)
        # A failed subcell leg spans two window steps. Try the central window
        # and its neighbours before fine-tuning merge length or moving away.
        while nearby := tuple(islice(windows, 3)):
            for merge in (SUBCELL, .7*SUBCELL):
                for k in nearby:
                    end = min(length, first+k*LANE_OFFSET)
                    for borrow in (0., .16, LANE_OFFSET, .08, .12, .04):
                        yield _ramp_track(goals, i, distances, end-3*SUBCELL,
                                          lane_offset+borrow, end=end, merge=merge)


def _straight_alternatives(goals, distances, lane_offset, blocked):
    borrows = (.04, .08, .12, .16, LANE_OFFSET) if len(goals) == 1 else (
        .04, .16, .08, .12, LANE_OFFSET)
    for borrow in borrows:
        depth = lane_offset+borrow
        track = [dict(shifted(goal, depth), detour=True) for goal in goals]
        if len(track) > 1:
            yield [*track[:-1], goals[-1]]
        yield track
        # A retry can start too close to shift the first remaining waypoint.
        # Keep the nominal prefix and ease across before the suspect segment.
        if distances[-1] >= SUBCELL-1e-8:
            at = distances[-1] if blocked is None else distances[max(0, blocked-1)]
            yield _ramp_track(goals, 0, distances, max(0., at-SUBCELL), depth)


def _scenario_local_tracks(goals, blocked):
    """Small inward corrections, not a lane-wide rewrite of a saved route."""
    # A companion-provided bus bypass already encodes deliberate lateral
    # geometry. Never infer a different lane or move that bypass here.
    if any(p.get('detour') for p in goals):
        return
    for i, distances in _straight_runs(goals):
        if not i <= blocked < i+len(distances):
            continue
        length = distances[-1]
        if length < 2*SUBCELL-1e-8:
            continue
        hit = (distances[blocked-i]+distances[max(0, blocked-i-1)])/2
        width = min(3*SUBCELL, length)
        middle = max(0., min(length-width, hit-width/2))
        starts = sorted({max(0., min(length-width, middle+delta))
                         for delta in (0., -SUBCELL/2, SUBCELL/2)},
                        key=lambda begin: abs(begin-middle))
        for depth in (.04, .08, .12):
            for begin in starts:
                candidate = _ramp_track(goals, i, distances, begin, depth, end=begin+width)
                # Stops and pivots retain both position and heading, even when
                # a caller omitted fixed_endpoint on the last waypoint.
                candidate[-1] = goals[-1]
                yield candidate


def select(goals, can_plan, *, lane_offset=LANE_OFFSET, deadline=None):
    """Return a complete validated route, possibly with extra detour poses.

    deadline is an absolute monotonic time; the caller must bound any blocking
    planner call by the same remaining time.
    """
    if deadline is None:
        deadline = time.monotonic() + 8.

    class Expired(Exception):
        pass

    def check(start, points):
        if time.monotonic() >= deadline:
            raise Expired
        result = can_plan(start, points)
        if time.monotonic() >= deadline:
            raise Expired
        return result

    try:
        return _select(goals, check, lane_offset, deadline)
    except Expired:
        return None


def _select(goals, can_plan, lane_offset, deadline):
    if can_plan(None, goals):
        return goals
    # Keep the full leg and its mandatory endpoint. A nearby physical return
    # may need a small local correction, not a stop or a whole-lane displacement.
    if any(p.get('scenario_route') for p in goals):
        if any(p.get('detour') for p in goals):
            return None
        blocked = _blocked_station(goals, can_plan)
        for candidate in _scenario_local_tracks(goals, blocked):
            if can_plan(None, candidate):
                return candidate
        return None
    # From the middle of the right lane, try inward up to the street axis,
    # then the existing curb-side alternatives. All still need planner clearance.
    offsets = (*(s for s in (.04, .08, .12, .16) if s < lane_offset),
               lane_offset, -.04, -.08)
    for offset in offsets:
        track = [shifted(goal, offset) for goal in goals]
        if can_plan(None, track):
            return track
    runs = list(_straight_runs(goals))
    blocked = (_blocked_station(goals, can_plan)
               if len(goals) > 2 and any(ds[-1] >= 3*SUBCELL-1e-8 for _, ds in runs)
               else None)
    detours = islice(_detours(goals, runs, lane_offset, blocked), 24)
    distances = [0.] if len(goals) == 1 else next(
        (ds for _, ds in runs if len(ds) == len(goals)), None)
    if distances is not None:
        # Prefer rejoining while probes are cheap, but don't spend the whole
        # deadline trying merges when a retry may already be across the axis.
        now = time.monotonic()
        switch_at = now + (deadline-now)/3
        if blocked == 0 and distances[-1] >= 3*SUBCELL-1e-8:
            switch_at = now  # Every closed window starts at the rejected first goal.
        elif blocked is not None and 0 < blocked < len(goals)-1:
            switch_at = now + 2*(deadline-now)/3  # Favor localized rejoining windows.
        while time.monotonic() < switch_at:
            track = next(detours, None)
            if track is None:
                break
            if can_plan(None, track):
                return track
        for track in _straight_alternatives(goals, distances, lane_offset, blocked):
            if can_plan(None, track):
                return track
    for track in detours:
        if can_plan(None, track):
            return track
    if len(goals) < 2:
        return None
    return _mixed(goals, offsets, can_plan)
