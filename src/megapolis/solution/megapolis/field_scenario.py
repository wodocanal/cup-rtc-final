"""Pure scenario compiler. Layout directions: N,E,S,W; step headings: E,S,W,N."""
from collections import deque
import math

from .field_grid import FIELD_SIZE
from .field_mission import HOUSES, RULE, TURN_SIGNS, cell_name, corner_site, step


_LABELS = {**{label: label for label in TURN_SIGNS}, 'bus': 'bus_stop', 'park': 'parking'}
_TURNS = (0, 1, 3)  # Stable BFS tie-break: straight, right, left. Never reverse.
_CELL = 120
_BOARD = 5 * _CELL
# Keep whole planning cells outside the same padded envelope as the runtime path check.
_MAX_VIA = 64
_MAX_ROUTE_CELLS = 160
_ROAD_CELLS = set(range(25)) - set(HOUSES)


def remaining_straight_targets(targets, pose, tolerance=.08):
    """Trim passed transit points, retaining the mandatory stop/pivot endpoint."""
    skip = 0
    for i, point in enumerate(targets[:-1]):
        dx, dy = pose['x']-point['x'], pose['y']-point['y']
        co, si = math.cos(point['yaw']), math.sin(point['yaw'])
        along, across = dx*co+dy*si, -dx*si+dy*co
        # A lateral miss must not turn a retry into a backward trip. Only
        # acknowledge passage within half a small cell of this straight.
        if math.hypot(dx, dy) <= tolerance or (along >= 0. and abs(across) <= .20):
            skip = i+1
    return targets[skip:]


def _object(value, keys, name):
    if not isinstance(value, dict):
        raise ValueError(f'{name}: ожидается объект.')
    if any(key not in keys for key in value):
        raise ValueError(f'{name}: неизвестное поле.')


def _index(value, allowed, message):
    if type(value) is not int or value not in allowed:
        raise ValueError(message)
    return value


def corner_geometry(house, side):
    """Return (board XY, wall-adjacent road, mission heading) for a downstream corner."""
    u, v, road, heading = corner_site(house, side)
    return (u * _CELL, v * _CELL), road, heading


def _approach(sign):
    _, cell, heading = corner_geometry(sign['house'], sign['side'])
    if sign['type'] in TURN_SIGNS:
        cell = step(cell, heading)  # The sign stands on the street BEFORE this junction.
    return cell, heading


def _turns(labels):
    return tuple(t for t in _TURNS if all(
        (label not in RULE or t == RULE[label])
        and not (label == 'no_left' and t == 3 or label == 'no_right' and t == 1)
        for label in labels))


def _bus_bounds(bus):
    half_x, half_y = (11.25, 22.5) if bus['vertical'] else (22.5, 11.25)
    return bus['x'] - half_x, bus['y'] - half_y, bus['x'] + half_x, bus['y'] + half_y


def _cell_bounds(cell):
    x, y = cell % 5 * _CELL, cell // 5 * _CELL
    return x, y, x + _CELL, y + _CELL


def _normalize_bus(bus):
    if bus is None:
        return None
    _object(bus, ('x', 'y', 'vertical'), 'Автобус')
    if type(bus.get('vertical')) is not bool:
        raise ValueError('Автобус: vertical должен быть логическим значением.')
    for axis in ('x', 'y'):
        v = bus.get(axis)
        if type(v) not in (int, float) or not 0 <= v <= _BOARD:
            raise ValueError(f'Автобус: координата {axis} должна быть числом от 0 до {_BOARD}.')
    left, top, right, bottom = _bus_bounds(bus)
    if min(left, top) < 0 or max(right, bottom) > _BOARD:
        raise ValueError('Автобус должен целиком находиться в пределах поля.')
    for house in HOUSES:
        x, y, x1, y1 = _cell_bounds(house)
        if left < x1 and right > x and top < y1 and bottom > y:
            raise ValueError(f'Автобус пересекает дом {cell_name(house)}.')
    return dict(bus)


def _blocked_cells(bus):
    # Do not turn the whole containing road cell into a keep-out region.  A
    # bus occupies a small rectangle inside a cell and Nav2 must be able to
    # route around that rectangle, including through the opposing lane.
    # Runtime path validation checks the actual bus silhouette instead.
    return []


def normalize(payload):
    """Copy a JSON layout, allowing missing goals in drafts. Raise ValueError on bad input."""
    _object(payload, ('enabled', 'direction', 'signs', 'bus', 'via',
                      'route_mode', 'route_cells', 'route_stops'), 'Сценарий')
    enabled = payload.get('enabled', False)
    if type(enabled) is not bool:
        raise ValueError('Поле enabled должно быть логическим значением.')
    direction = payload.get('direction', 'right')
    if direction not in ('right', 'down'):
        raise ValueError('Направление старта: right (вправо) или down (вниз).')
    raw_signs = payload.get('signs', [])
    if not isinstance(raw_signs, list) or len(raw_signs) > len(HOUSES) * 4:
        raise ValueError('Знаки должны быть списком не более чем из 16 угловых позиций.')
    signs, mounts, applied = [], set(), {}
    counts = {'bus': 0, 'park': 0}
    for i, raw in enumerate(raw_signs, 1):
        name = f'Знак №{i}'
        _object(raw, ('house', 'side', 'slot', 'direction', 'type'), name)
        house = _index(raw.get('house'), HOUSES, f'{name}: неверный номер дома.')
        side = _index(raw.get('side'), range(4), f'{name}: сторона дома должна быть от 0 до 3.')
        slot = _index(raw.get('slot'), (1,), f'{name}: нужен конечный угол стены (slot=1). '
                      'Старую расстановку необходимо проверить и сохранить заново.')
        face = _index(raw.get('direction'), range(4), f'{name}: неверное направление.')
        if face != (side + 1) % 4:
            raise ValueError(f'{name}: встречное направление недопустимо. '
                             'Проверьте углы и сохраните расстановку заново.')
        kind = raw.get('type')
        if not isinstance(kind, str) or kind not in _LABELS:
            raise ValueError(f'{name}: неизвестный тип знака.')
        mount = house, side, slot
        if mount in mounts:
            raise ValueError(f'{name}: место на доме {cell_name(house)} уже занято.')
        mounts.add(mount)
        sign = dict(house=house, side=side, slot=slot, direction=face, type=kind)
        state = _approach(sign)
        labels = applied.setdefault(state, set())
        label = _LABELS[kind]
        if label in labels or (kind in counts and labels & {'bus_stop', 'parking'}):
            raise ValueError(f'{name}: повтор или конфликт знаков на подъезде к {cell_name(state[0])}.')
        labels.add(label)
        if not _turns(labels):
            raise ValueError(f'{name}: противоречивые указания на перекрёстке {cell_name(state[0])}.')
        if kind in counts:
            counts[kind] += 1
        signs.append(sign)
    if counts['bus'] > 2 or counts['park'] > 1:
        raise ValueError('Допускаются не более двух остановок и одной парковки.')

    via = payload.get('via', [])
    if not isinstance(via, list) or len(via) > _MAX_VIA:
        raise ValueError(f'Промежуточные клетки: нужен список длиной не более {_MAX_VIA}.')
    for c in via:
        _index(c, range(25), 'Промежуточная клетка должна быть целым числом от 0 до 24.')
        if c in HOUSES:
            raise ValueError(f'Промежуточная клетка {cell_name(c)} занята домом.')
    # ``signs`` keeps old saved layouts working; new editor layouts use one of
    # the explicit route modes and therefore do not depend on sign placement.
    route_mode = payload.get('route_mode', 'signs')
    if route_mode not in ('signs', 'manual', 'blind'):
        raise ValueError('Режим маршрута: signs, manual или blind.')
    raw_route = payload.get('route_cells', [])
    if not isinstance(raw_route, list) or len(raw_route) > _MAX_ROUTE_CELLS:
        raise ValueError(f'Маршрут должен содержать от 0 до {_MAX_ROUTE_CELLS} малых клеток.')
    for i, small in enumerate(raw_route):
        _index(small, range(100), f'Малая клетка маршрута №{i + 1} должна быть от 0 до 99.')
        large = (small // 10 // 2) * 5 + (small % 10 // 2)
        if large in HOUSES:
            raise ValueError(f'Малая клетка маршрута №{i + 1} находится в доме {cell_name(large)}.')
        if i:
            prev = raw_route[i - 1]
            if abs(prev // 10 - small // 10) + abs(prev % 10 - small % 10) != 1:
                raise ValueError(f'Маршрут: малые клетки №{i} и №{i + 1} не соседние.')
    # The physical A1 start is the small cell nearest the B2 house. For the
    # right-facing start this is the lower-right subcell (11); the down-facing
    # lane remains in the lower-left subcell (10).
    start_small = 11 if direction == 'right' else 10
    if raw_route and raw_route[0] != start_small:
        raise ValueError(f'Первой должна быть малая стартовая клетка {start_small}.')
    result = dict(enabled=enabled, direction=direction, signs=signs,
                  bus=_normalize_bus(payload.get('bus')), via=list(via))
    if 'route_mode' in payload or 'route_cells' in payload:
        result.update(route_mode=route_mode, route_cells=list(raw_route))
    if 'route_stops' in payload:
        stops = payload['route_stops']
        if not isinstance(stops, list) or any(type(i) is not int or not 0 <= i < len(raw_route) for i in stops):
            raise ValueError('Остановки должны ссылаться на точки маршрута.')
        result['route_stops'] = sorted(set(stops))
    return result


def _small_heading(a, b, fallback):
    dr, dc = b // 10 - a // 10, b % 10 - a % 10
    return {(0, 1): 0, (1, 0): 1, (0, -1): 2, (-1, 0): 3}.get((dr, dc), fallback)


def route_segments(points):
    """Split an exact small-cell route at turns without losing its pivot.

    ``heading`` on a route point describes the move *from* that point to the
    next one. Therefore the destination of the last move before a turn is the
    shared pivot: it belongs to the preceding segment, while the next segment
    starts from the same measured pose after an in-place turn.
    """
    if not points:
        return []
    if len(points) == 1:
        return []
    segments = []
    segment_heading = None
    segment_start = points[0]
    targets = []
    for start, destination in zip(points, points[1:]):
        heading = start['heading']
        if segment_heading is None:
            segment_heading = heading
            segment_start = start
        elif heading != segment_heading or start.get('stop_seconds'):
            segments.append(dict(heading=segment_heading, start=dict(segment_start),
                                 points=targets))
            segment_heading = heading
            segment_start = start
            targets = []
        # Use the segment heading for the target pose. At a corner the rover
        # must arrive facing the old segment before the next segment spins.
        targets.append(dict(destination, heading=heading))
    segments.append(dict(heading=segment_heading, start=dict(segment_start),
                         points=targets))
    return segments


def _manual_plan(layout):
    route = layout['route_cells']
    if not route:
        return dict(valid=False, errors=['Выберите стартовую малую клетку и продолжите маршрут.'],
                    steps=[], blocked_cells=[], route_points=[], route_mode='manual')
    start_heading = 0 if layout['direction'] == 'right' else 1
    points = []
    heading = start_heading
    for i, small in enumerate(route):
        if i + 1 < len(route):
            heading = _small_heading(small, route[i + 1], heading)
        points.append(dict(small_cell=small, heading=heading))
        if i in layout.get('route_stops', []):
            points[-1]['stop_seconds'] = 5
    steps = []
    for point in points:
        large = (point['small_cell'] // 10 // 2) * 5 + (point['small_cell'] % 10 // 2)
        if not steps or steps[-1]['cell'] != large:
            steps.append(dict(cell=large, heading=point['heading'], labels=[]))
    return dict(valid=True, errors=[], steps=steps, blocked_cells=[],
                route_points=points, route_mode='manual')


def _blind_plan(layout):
    """Explore roads on a contiguous, right-hand-lane small-cell graph."""
    def large(small):
        return small // 20 * 5 + small % 10 // 2

    def lane_allows(small, heading):
        cell = large(small)
        col, row = cell % 5, cell // 5
        if col % 2 == row % 2:
            return True  # Junction: turns and lane changes are possible here.
        if row % 2 == 0:
            return heading == (0 if small // 10 % 2 else 2)
        return heading == (1 if small % 2 == 0 else 3)

    heading = 0 if layout['direction'] == 'right' else 1
    route = [11 if heading == 0 else 10]
    visited = {0}

    def extend(target):
        initial = (route[-1], heading)
        queue, parent = deque([initial]), {initial: None}
        while queue:
            node = queue.popleft()
            small, facing = node
            if large(small) == target:
                tail = []
                while parent[node] is not None:
                    tail.append(node[0])
                    node = parent[node]
                route.extend(reversed(tail))
                return facing
            for turn in _TURNS:
                direction = (facing + turn) % 4
                dx, dy = ((1, 0), (0, 1), (-1, 0), (0, -1))[direction]
                x, y = small % 10 + dx, small // 10 + dy
                if not (0 <= x < 10 and 0 <= y < 10):
                    continue
                other = y * 10 + x
                child = (other, direction)
                if (large(other) in _ROAD_CELLS and child not in parent
                        and lane_allows(small, direction)
                        and lane_allows(other, direction)):
                    parent[child] = (small, facing)
                    queue.append(child)
        raise ValueError('В слепом режиме не удалось построить маршрут до дорожной клетки.')

    while visited != _ROAD_CELLS:
        current = large(route[-1])
        target = min(_ROAD_CELLS - visited, key=lambda c: (
            abs(c % 5 - current % 5) + abs(c // 5 - current // 5), c))
        heading = extend(target)
        visited.update(large(small) for small in route)
    if large(route[-1]) != 5:
        extend(5)
    result = _manual_plan(dict(layout, route_cells=route, route_stops=[]))
    result['route_mode'] = 'blind'
    return result


def compile_plan(layout):
    """Return A1 through parking, inclusive, in field_mission heading conventions.

    Each arrival can satisfy one ordered via entry. The enabled flag belongs to
    the caller, so disabled drafts can be previewed. Invalid plans have no steps.
    """
    result = dict(valid=False, errors=[], steps=[], blocked_cells=[])
    try:
        layout = normalize(layout)
    except ValueError as exc:
        result['errors'].append(str(exc))
        return result

    labels = {}
    for sign in layout['signs']:
        labels.setdefault(_approach(sign), []).append(_LABELS[sign['type']])
    labels = {state: sorted(names) for state, names in labels.items()}
    stops = {state: 1 << i for i, state in enumerate(sorted(
        state for state in labels if 'bus_stop' in labels[state]))}
    parking = next((state for state in labels if 'parking' in labels[state]), None)
    via = layout['via']
    h = 0 if layout['direction'] == 'right' else 1
    result['blocked_cells'] = _blocked_cells(layout['bus'])
    blocked = set(result['blocked_cells'])
    errors = result['errors']
    if len(stops) != 2 or parking is None:
        errors.append('Для маршрута нужны ровно две разные остановки и одна парковка.')
    if 0 in blocked or step(0, h) in blocked:
        errors.append('Автобус перекрывает старт A1 или выезд в выбранном направлении.')
    required = set(via) | {c for c, _ in stops}
    if parking is not None:
        required.add(parking[0])
    for cell in sorted(required & blocked):
        errors.append(f'Автобус перекрывает обязательную клетку {cell_name(cell)}.')
    route_mode = layout.get('route_mode', 'signs')
    if route_mode in ('manual', 'blind'):
        if route_mode == 'manual':
            result.update(_manual_plan(layout))
        else:
            result.update(_blind_plan(layout))
        result['blocked_cells'] = _blocked_cells(layout['bus'])
        if any(p['small_cell'] // 10 // 2 * 5 + (p['small_cell'] % 10 // 2) in result['blocked_cells']
               for p in result['route_points']):
            result['valid'] = False
            result['steps'] = []
            result['errors'] = ['Автобус перекрывает малую клетку заданного маршрута.']
        return result

    if errors:
        return result

    # Breadth-first on arrival, served-stop mask and length of the matched via prefix.
    # Parent pointers reconstruct one shortest route without copying paths into the queue.
    start = (0, h, 0, int(bool(via) and via[0] == 0))
    parents = {start: None}
    queue = deque([start])
    while queue:
        node = queue.popleft()
        cell, heading, mask, idx = node
        if (cell, heading) == parking and mask == 3:
            if idx != len(via):
                continue  # Mission parks here; it cannot leave to finish the via list.
            path = []
            while node is not None:
                state = node[:2]
                path.append(dict(cell=state[0], heading=state[1], labels=list(labels.get(state, ()))))
                node = parents[node]
            result.update(valid=True, steps=path[::-1])
            return result
        turns = (0,) if node == start else _turns(labels.get((cell, heading), ()))
        for turn in turns:
            d = (heading + turn) % 4
            other = step(cell, d)
            if other is None or other in blocked:
                continue
            child = (other, d, mask | stops.get((other, d), 0),
                     idx + int(idx < len(via) and via[idx] == other))
            if child not in parents:
                parents[child] = node
                queue.append(child)
    errors.append('Нет разрешённого маршрута через заданные клетки по порядку, '
                  'две остановки и парковку. Проверьте направления знаков и свободные проезды.')
    return result
