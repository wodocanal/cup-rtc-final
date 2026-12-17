"""Reduce requested controls, not measured poses, to straight-leg endpoints."""
import math
import json


def split_bus_actions(actions):
    """Split only marked detours, keeping their entry and lane-return vertices.

    Original action indices survive splitting for stop/journal references. The
    last nominal point before a detour remains the Nav2 endpoint; the first
    nominal point after it belongs to the odometry bypass, never to a shortcut.
    """
    result = []
    for index, action in enumerate(actions):
        if action['type'] != 'drive':
            result.append((index, dict(action)))
            continue
        points = action['points']
        cursor = 0
        while cursor < len(points):
            first = next((i for i in range(cursor, len(points)) if points[i].get('detour')), None)
            if first is None:
                result.append((index, dict(action, points=points[cursor:])))
                break
            if first > cursor:
                result.append((index, dict(action, points=points[cursor:first])))
            end = first
            while end < len(points) and points[end].get('detour'):
                end += 1
            if end == len(points):
                raise ValueError('Объезд должен завершаться возвращением в полосу в том же действии')
            result.append((index, dict(action, points=points[first:end+1], bus_bypass=True)))
            cursor = end + 1
            if cursor < len(points):
                # Reconfirm the global lane direction before handing control back.
                result.append((index, dict(type='turn', heading=action['heading'])))
    return result


def controller_event(line):
    """Read bounded transition diagnostics; never interpret log text as commands."""
    marker = 'FIELD_SEGMENT '
    if marker not in line or len(line) > 4096:
        return None
    try:
        data, _ = json.JSONDecoder().raw_decode(line.split(marker, 1)[1].lstrip())
        if not isinstance(data, dict) or data.get('event') not in ('turn', 'segment_drive', 'segment_reached'):
            return None
        pose = data['pose']
        if not isinstance(pose, dict) or not all(math.isfinite(float(pose[k])) for k in ('x', 'y', 'yaw')):
            return None
        return data
    except (ValueError, KeyError, TypeError):
        return None


def endpoints(goals):
    if len(goals) < 2:
        return [dict(p) for p in goals]

    def same_direction(ax, ay, bx, by):
        scale = math.hypot(ax, ay) * math.hypot(bx, by)
        return (scale > 1e-12 and ax * bx + ay * by > 0
                and abs(ax * by - ay * bx) <= scale * 1e-5)

    points = []
    for goal in goals:
        if points and math.hypot(goal['x']-points[-1]['x'], goal['y']-points[-1]['y']) < 1e-8:
            points[-1] = dict(goal)
        else:
            points.append(dict(goal))
    if len(points) < 2:
        return points
    result = []
    first, following = points[:2]
    # A normal entry control lies on the nominal lane. Aim at its far end
    # from the real pose, rather than inserting a tiny lane-rejoining leg.
    # A shifted bus control is a genuine corner and must never be skipped.
    yaw = first['yaw']
    if first.get('detour') or not same_direction(
            math.cos(yaw), math.sin(yaw), following['x']-first['x'], following['y']-first['y']):
        result.append(first)
    for before, point, after in zip(points, points[1:], points[2:]):
        if not same_direction(point['x']-before['x'], point['y']-before['y'],
                              after['x']-point['x'], after['y']-point['y']):
            result.append(point)
    result.append(points[-1])
    return result


def execution_controls(goals, start):
    """Validate the same rotation-at-rest / translation geometry we execute."""
    result = []
    previous = dict(start)
    for goal in endpoints(goals):
        dx, dy = goal['x']-previous['x'], goal['y']-previous['y']
        if math.hypot(dx, dy) < 1e-8:
            continue
        yaw = math.atan2(dy, dx)
        # A duplicate XY with the outgoing yaw makes LaneSegment check the
        # swept rotation here, not a fictional changing yaw during translation.
        result.append(dict(previous, yaw=yaw))
        previous = dict(goal, yaw=yaw)
        result.append(previous)
    return result or [dict(goals[-1])]
