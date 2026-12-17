"""Pure companion-side compiler and rover-side manifest validator.

Coordinates are metres in the field grid, never map/world coordinates. Drive
points are destinations (the preceding pose is implicit); turn and wait do not
translate. Invalid input raises ValueError. The revision is SHA-256 of UTF-8
JSON with sorted keys, compact separators, ensure_ascii=True, allow_nan=False,
excluding only the top-level revision. It is an integrity check, not a signature.
The rover validates a manifest without calling compile_plan or needing a layout.
"""
from copy import deepcopy
import hashlib
import json
import math

from . import field_grid, field_scenario, scenario_clearance


MAX_ACTIONS = 1024
MAX_POINTS = 2048
_EPS = 1e-8
_GRID = dict(x=0., y=0., yaw=0.)
_VECTORS = ((1, 0), (0, 1), (-1, 0), (0, -1))


def _object(value, required, optional=()):
    if type(value) is not dict or not set(required) <= value.keys():
        raise ValueError('Ожидается объект с полями: ' + ', '.join(required))
    if value.keys() - set(required) - set(optional):
        raise ValueError('В объекте есть неизвестные поля.')


def _number(value, low, high, name):
    if (type(value) not in (int, float) or not low <= value <= high
            or not math.isfinite(value)):
        raise ValueError(f'{name}: требуется конечное число в диапазоне [{low}, {high}].')
    return value


def _integer(value, low, high, name):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'{name}: требуется целое число в диапазоне [{low}, {high}].')
    return value


def _large(small):
    return small // 20 * 5 + small % 10 // 2


def _point(small):
    return dict(u=round((small % 10 + .5) * .4, 8),
                v=round((small // 10 + .5) * .4, 8), small_cell=small)


def _cell_center(small, axis):
    index = small % 10 // 2 if axis == 'u' else small // 20
    return round((index + .5) * .8, 8)


def _start(direction):
    if type(direction) is not str or direction not in ('right', 'down'):
        raise ValueError('direction: выберите right (вправо) или down (вниз).')
    return dict(u=.6 if direction == 'right' else .2, v=.6,
                heading=0 if direction == 'right' else 1)


def _revision(payload):
    body = {key: value for key, value in payload.items() if key != 'revision'}
    return hashlib.sha256(json.dumps(body, sort_keys=True, separators=(',', ':'),
                                    ensure_ascii=True, allow_nan=False).encode('utf-8')).hexdigest()


def snap_bus(bus):
    """Snap within the containing road cell; reject houses/outside, not relocate.

    Input/output coordinates use the 600 px board. A transverse centreline tie
    selects the lower pixel lane (30); cell-boundary ties select the next cell.
    """
    _object(bus, ('x', 'y', 'vertical'))
    if type(bus['vertical']) is not bool:
        raise ValueError('bus.vertical: требуется логическое значение.')
    x = _number(bus['x'], 0, 600, 'bus.x')
    y = _number(bus['y'], 0, 600, 'bus.y')
    if x == 600 or y == 600:
        raise ValueError('Автобус должен находиться в дорожной клетке внутри поля.')
    col, row = int(x // 120), int(y // 120)
    if row * 5 + col in field_grid.HOUSE_CELLS:
        raise ValueError('Автобус находится в доме; переместите его в дорожную клетку.')
    if bus['vertical']:
        x, y = col * 120 + (30 if x % 120 <= 60 else 90), row * 120 + 60
    else:
        x, y = col * 120 + 60, row * 120 + (30 if y % 120 <= 60 else 90)
    return dict(x=x, y=y, vertical=bus['vertical'])


def _bus_heading(bus):
    if bus['vertical']:
        return 1 if bus['x'] % 120 == 30 else 3
    return 0 if bus['y'] % 120 == 90 else 2


def _virtual_bus_clear(bus, points):
    return scenario_clearance.virtual_bus_center_path_clear(
        _GRID, bus, [(p['u'], -p['v']) for p in points])


def _bus_clear(bus, points):
    return scenario_clearance.bus_path_clear(
        _GRID, bus, [(p['u'], -p['v']) for p in points])


def _route_points(layout, plan):
    if type(plan) is not dict or plan.get('valid') is not True:
        errors = plan.get('errors', []) if isinstance(plan, dict) else []
        raise ValueError('Некорректный план сценария: ' + str(errors))
    points = plan.get('route_points')
    if type(points) is not list or not 1 <= len(points) <= MAX_POINTS:
        raise ValueError(f'route_points: требуется непрерывный маршрут из 1–{MAX_POINTS} малых клеток.')
    for p in points:
        _object(p, ('small_cell', 'heading'), ('stop_seconds',))
        _integer(p['small_cell'], 0, 99, 'small_cell')
        _integer(p['heading'], 0, 3, 'heading')
        if _large(p['small_cell']) in field_grid.HOUSE_CELLS:
            raise ValueError('Маршрут проходит через дом.')
        if 'stop_seconds' in p and (type(p['stop_seconds']) is not int or p['stop_seconds'] != 5):
            raise ValueError('Остановка на маршруте должна длиться ровно 5 секунд.')
    expected_start = 11 if layout['direction'] == 'right' else 10
    if points[0]['small_cell'] != expected_start:
        raise ValueError('Маршрут должен начинаться в фиксированной стартовой точке A1.')
    for a, b in zip(points, points[1:]):
        delta = b['small_cell'] % 10 - a['small_cell'] % 10, b['small_cell'] // 10 - a['small_cell'] // 10
        if delta != _VECTORS[a['heading']]:
            raise ValueError('Маршрут должен идти по соседним малым клеткам согласно heading каждой точки.')
    if layout['route_mode'] == 'manual':
        stops = [i for i, p in enumerate(points) if p.get('stop_seconds')]
        if ([p['small_cell'] for p in points] != layout['route_cells']
                or stops != layout.get('route_stops', [])):
            raise ValueError('Переданный план не соответствует маршруту или остановкам ручного сценария.')
    return points


def compile_actions(layout, plan=None):
    """Compile manual/blind layouts to a deterministic v1 action manifest.

    Optional plan is an already compiled field_scenario plan. Legacy signs must
    be converted to manual/blind by the editor. Input objects are never mutated.
    Bus bypasses only move transit points in its own cell/lane/direction to the
    transverse cell centre (0.20 m inward), preserving longitudinal coordinates.
    Fixed start, final destination, stops and pivots never move and retain their
    full-body bus check. Transit validation checks virtual centre guidance only,
    not physical body clearance along the route.
    """
    if type(layout) is not dict:
        raise ValueError('Сценарий должен быть объектом.')
    if layout.get('route_mode') not in ('manual', 'blind'):
        raise ValueError('Старый режим signs не поддерживается; выберите manual или blind.')
    layout = dict(layout)
    if layout.get('bus') is not None:
        layout['bus'] = snap_bus(layout['bus'])
    layout = field_scenario.normalize(layout)
    points = _route_points(layout, field_scenario.compile_plan(layout) if plan is None else plan)
    start = _start(layout['direction'])
    actions = []
    heading = start['heading']
    if points[0].get('stop_seconds'):
        actions.append(dict(type='wait', seconds=5))
    for segment in field_scenario.route_segments(points):
        if segment['heading'] != heading:
            heading = segment['heading']
            actions.append(dict(type='turn', heading=heading))
        actions.append(dict(type='drive', heading=heading,
                            points=[_point(p['small_cell']) for p in segment['points']]))
        if segment['points'][-1].get('stop_seconds'):
            actions.append(dict(type='wait', seconds=5))

    bus = layout.get('bus')
    if bus:
        bus_cell = int(bus['y'] // 120) * 5 + int(bus['x'] // 120)
        bus_heading = _bus_heading(bus)
        transverse = 'u' if bus['vertical'] else 'v'
        bus_lane = bus['x' if bus['vertical'] else 'y'] / 150.
        for i, action in enumerate(actions):
            if action['type'] != 'drive' or action['heading'] != bus_heading:
                continue
            for j, p in enumerate(action['points']):
                if (_large(p['small_cell']) != bus_cell
                        or abs(p[transverse] - bus_lane) > _EPS):
                    continue
                endpoint = j == len(action['points']) - 1
                mandatory = endpoint and (i == len(actions) - 1 or actions[i + 1]['type'] in ('wait', 'turn'))
                if not mandatory:
                    p[transverse] = _cell_center(p['small_cell'], transverse)
                    p['detour'] = True
        previous = start
        if not _bus_clear(bus, [previous]):
            raise ValueError('Автобус перекрывает фиксированный старт; переместите автобус или измените маршрут.')
        for action in actions:
            if action['type'] == 'drive':
                # Every compiled drive ends at a fixed stop, pivot or finish.
                if (not _virtual_bus_clear(bus, [previous, *action['points']])
                        or not _bus_clear(bus, [action['points'][-1]])):
                    raise ValueError('Автобус перекрывает обязательную остановку, поворот или локальный объезд. '
                                     'Переместите автобус или измените маршрут: точки соседних клеток сдвигать нельзя.')
                previous = action['points'][-1]

    payload = dict(version=1, frame='field_grid', cell_size_m=.8, field_size_m=4.,
                   direction=layout['direction'], start=start, actions=actions)
    payload['revision'] = _revision(payload)
    return validate_action_plan(payload)


def validate_action_plan(payload, direction=None):
    """Validate and return a detached manifest, without compiling on the rover.

    Bounds: 1024 actions and 2048 total destinations. Continuity is implicit from
    start/last destination, nominal cells must be adjacent, and only an inward
    transverse detour exactly to the large-cell centre is permitted (0.20 m).
    Waits/pivots/endpoints are nominal. Bus placement is not part of v1: only
    the compiler checks virtual bus centre guidance and bus-cell locality.
    Neither validator certifies physical clearance; runtime full-footprint
    obstacle/costmap checks remain necessary.
    """
    _object(payload, ('version', 'frame', 'cell_size_m', 'field_size_m',
                      'direction', 'start', 'actions', 'revision'))
    if type(payload['version']) is not int or payload['version'] != 1:
        raise ValueError('Неподдерживаемая версия плана действий.')
    if type(payload['frame']) is not str or payload['frame'] != 'field_grid':
        raise ValueError('Система координат действий должна быть field_grid.')
    _number(payload['cell_size_m'], .8, .8, 'cell_size_m')
    _number(payload['field_size_m'], 4., 4., 'field_size_m')
    expected = _start(payload['direction'])
    if direction is not None:
        _start(direction)
        if direction != payload['direction']:
            raise ValueError('direction плана не соответствует стартовому направлению ровера.')
    start = payload['start']
    _object(start, ('u', 'v', 'heading'))
    for axis in ('u', 'v'):
        _number(start[axis], expected[axis], expected[axis], 'start.' + axis)
    _integer(start['heading'], expected['heading'], expected['heading'], 'start.heading')
    actions = payload['actions']
    if type(actions) is not list or len(actions) > MAX_ACTIONS:
        raise ValueError(f'actions: требуется список не более чем из {MAX_ACTIONS} действий.')
    previous = dict(start, small_cell=11 if payload['direction'] == 'right' else 10)
    heading, total = start['heading'], 0
    last_type = None
    for i, action in enumerate(actions):
        if type(action) is not dict or type(action.get('type')) is not str:
            raise ValueError('Каждое действие должно быть объектом со строковым полем type.')
        kind = action['type']
        if kind == 'turn':
            _object(action, ('type', 'heading'))
            target = _integer(action['heading'], 0, 3, 'turn.heading')
            if (target == heading or previous.get('detour', False) or i + 1 == len(actions)
                    or type(actions[i + 1]) is not dict or actions[i + 1].get('type') != 'drive'):
                raise ValueError('Поворот должен менять heading в штатной точке и непосредственно предшествовать drive.')
            heading = target
        elif kind == 'wait':
            _object(action, ('type', 'seconds'))
            _integer(action['seconds'], 5, 5, 'wait.seconds')
            if last_type == 'wait' or previous.get('detour', False):
                raise ValueError('Ожидание допустимо только один раз подряд в штатной точке маршрута.')
        elif kind == 'drive':
            _object(action, ('type', 'heading', 'points'))
            if _integer(action['heading'], 0, 3, 'drive.heading') != heading:
                raise ValueError('Перед изменением heading движения требуется отдельное действие turn.')
            points = action['points']
            if type(points) is not list or not 1 <= len(points) <= MAX_POINTS:
                raise ValueError(f'points: для drive требуется список из 1–{MAX_POINTS} точек.')
            total += len(points)
            if total > MAX_POINTS:
                raise ValueError(f'Общее число точек превышает лимит {MAX_POINTS}.')
            dx, dy = _VECTORS[heading]
            along, across = ('u', 'v') if dx else ('v', 'u')
            for p in points:
                _object(p, ('u', 'v', 'small_cell'), ('detour',))
                small = _integer(p['small_cell'], 0, 99, 'small_cell')
                if _large(small) in field_grid.HOUSE_CELLS:
                    raise ValueError('Точка движения находится в доме.')
                for axis in ('u', 'v'):
                    _number(p[axis], 0, 4, 'point.' + axis)
                if 'detour' in p and type(p['detour']) is not bool:
                    raise ValueError('detour: требуется логическое значение.')
                nominal = _point(small)
                delta = small % 10 - previous['small_cell'] % 10, small // 10 - previous['small_cell'] // 10
                if delta != (dx, dy):
                    raise ValueError('Движение должно идти последовательно по соседним клеткам в направлении heading.')
                if abs(p[along] - nominal[along]) > _EPS:
                    raise ValueError('Объезд не должен изменять продольные координаты точек.')
                offset = p[across] - nominal[across]
                if p.get('detour', False):
                    lane = (small // 10 % 2) if dx else (small % 2)
                    expected_lane = 1 if heading in (0, 3) else 0
                    if (lane != expected_lane
                            or abs(p[across] - _cell_center(small, across)) > _EPS):
                        raise ValueError('Объезд должен смещать точку правой полосы ровно в поперечный центр большой клетки (0,20 м).')
                elif abs(offset) > _EPS:
                    raise ValueError('Точки без detour должны сохранять штатные координаты.')
                previous = p
        else:
            raise ValueError('Неизвестный тип действия.')
        last_type = kind
    if previous.get('detour', False):
        raise ValueError('Маршрут должен завершаться в штатной точке, а не посреди объезда.')
    revision = payload['revision']
    if type(revision) is not str or len(revision) != 64 or revision != _revision(payload):
        raise ValueError('Контрольная сумма revision плана действий не совпадает.')
    return deepcopy(payload)
