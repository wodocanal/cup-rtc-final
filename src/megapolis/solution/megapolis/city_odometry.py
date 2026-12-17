"""Planar odometry anchored at A1; no map TF or navigation action required."""
import math

from .field_mission import lane, step


def project_xy(anchor, x, y):
    delta = anchor['map_yaw'] - anchor['odom_yaw']
    c, s = math.cos(delta), math.sin(delta)
    dx, dy = x - anchor['odom_x'], y - anchor['odom_y']
    return anchor['map_x'] + c*dx - s*dy, anchor['map_y'] + s*dx + c*dy


def vision_blocker(frame, now):
    if frame is None:
        return 'Нет кадров от модели best. Проверьте камеру и детектор; знак перед камерой не нужен.'
    age = now-frame[0]
    if not 0 <= age < 6:
        return f'Кадр best устарел ({age:.1f} с). Проверьте поток USB-камеры.'
    return ''


def project(anchor, pose):
    """Convert an odom pose into the calibrated map frame."""
    x, y = project_xy(anchor,pose['x'],pose['y'])
    return dict(
        x=x, y=y,
        yaw=math.remainder(anchor['map_yaw'] + pose['yaw'] - anchor['odom_yaw'], math.tau),
    )


def anchor(map_pose, odom_pose):
    return dict(
        map_x=map_pose['x'], map_y=map_pose['y'], map_yaw=map_pose['yaw'],
        odom_x=odom_pose['x'], odom_y=odom_pose['y'], odom_yaw=odom_pose['yaw'],
    )


def body_delta(pose, target):
    """Return forward/left displacement from the current odom pose."""
    dx, dy = target['x'] - pose['x'], target['y'] - pose['y']
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return c * dx + s * dy, -s * dx + c * dy


def primitives(grid, cell, heading, direction):
    target = lane(grid, step(cell, direction), direction, -.16)
    if heading != direction:
        # Intersection of incoming/outgoing right-hand lane center lines.
        corner = lane(grid, cell, heading, (1 if (direction-heading)%4==1 else -1)*(-22/150))
        # Right turn is on the near edge, left on the far edge.
        yield 'move', corner
        yield 'turn', dict(corner, yaw=target['yaw'])
    yield 'move', target


def command(kind, pose, target, differential=False):
    """Body-frame twist and arrival flag. No timed open-loop motions."""
    dx, dy = target['x']-pose['x'], target['y']-pose['y']
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    fwd, left = c*dx+s*dy, -s*dx+c*dy
    angle = math.remainder(target['yaw']-pose['yaw'], math.tau)
    length = math.hypot(dx, dy)
    if kind == 'turn' or length < .035:
        if abs(angle) < .065:
            return (0.,0.,0.), True
        return (0.,0.,max(-.52,min(.52,1.8*angle))), False
    gain = min(1.5, .18/length)
    if differential:
        bearing = math.atan2(left,fwd)
        return (gain*length*max(0.,math.cos(bearing)) if abs(bearing)<.55 else 0.,
                0.,max(-.48,min(.48,2*bearing))), False
    return (gain*fwd, gain*left, max(-.45,min(.45,1.8*angle))), False


def corridor_blocked(points, velocity):
    vx, vy, wz = velocity
    speed = math.hypot(vx, vy)
    if speed < .001:
        return abs(wz) > .001 and any(math.hypot(x,y)<.17 for x,y in points)
    c,s = vx/speed, vy/speed
    return any(0 < x*c+y*s < .14 + speed*.65 and abs(-x*s+y*c)<.12 for x,y in points)
