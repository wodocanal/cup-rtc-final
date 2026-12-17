"""Check a Nav2 path against the placed test bus without publishing a fake scan."""
import math

from . import field_grid


# Circumscribed padded body radius, independent of lane/centreline policy.
BODY_RADIUS_M = math.hypot(.135, .140)


def bus_detour(grid, bus, start, goals):
    """Replace obstructed straight waypoints with a body-clear passing leg."""
    if not bus or bus_path_clear(grid, bus, [(p['x'], p['y']) for p in [start, *goals]]):
        return goals
    yaw = goals[-1]['yaw']
    dx, dy = math.cos(yaw), math.sin(yaw)
    nx, ny = -dy, dx
    scale = field_grid.FIELD_SIZE / 600.
    bx, by = field_grid.world(grid, bus['x']*scale, bus['y']*scale)
    def project(p):
        x, y = p['x']-bx, p['y']-by
        return x*dx+y*dy, x*nx+y*ny
    a, lane = project(start)
    end, end_lane = project(goals[-1])
    angle = yaw-grid['yaw']
    hx, hy = (.075, .15) if bus['vertical'] else (.15, .075)
    along = abs(math.cos(angle))*hx + abs(math.sin(angle))*hy
    across = abs(math.sin(angle))*hx + abs(math.cos(angle))*hy
    clearance = BODY_RADIUS_M + .035
    entry, leave = -along-clearance-.15, along+clearance+.15
    if a >= entry or end <= leave:
        raise ValueError('Недостаточно места до или после автобуса для безопасного объезда')
    def point(t, lateral):
        return dict(x=bx+dx*t+nx*lateral, y=by+dy*t+ny*lateral, yaw=yaw)
    candidates = []
    for side in (1, -1):
        lateral = side*(across+clearance)
        track = [point(entry-.15, lane), point(entry, lateral),
                 point(leave, lateral), point(leave+.15, end_lane)]
        if project(track[0])[0] <= a or project(track[-1])[0] >= end:
            continue
        track += [goals[-1]]
        if bus_path_clear(grid, bus, [(p['x'],p['y']) for p in [start,*track]]):
            candidates.append((abs(lateral-lane), track))
    if not candidates:
        raise ValueError('Нет безопасного объезда автобуса на этом участке')
    return min(candidates, key=lambda item:item[0])[1]


def bus_path_clear(grid, bus, xy):
    """Check the full swept body; the default for physical clearance callers."""
    return _bus_path_clear(grid, bus, xy, BODY_RADIUS_M)


def virtual_bus_center_path_clear(grid, bus, xy):
    """Check only a centre polyline against the virtual bus rectangle.

    Explicit companion-compiler guidance policy, NOT physical body clearance.
    Endpoints and connecting segments must not touch/cross the rectangle.
    This must never replace Nav2 footprint/costmap collision checks.
    """
    return _bus_path_clear(grid, bus, xy, 0.)


def _bus_path_clear(grid, bus, xy, radius):
    if bus is None:
        return True
    scale = 600. / field_grid.FIELD_SIZE
    cx, cy = bus['x'] / scale, bus['y'] / scale
    hx, hy = (.075, .15) if bus['vertical'] else (.15, .075)
    c, s = math.cos(grid['yaw']), math.sin(grid['yaw'])
    previous = None
    for x, y in xy:
        dx, dy = x-grid['x'], y-grid['y']
        x, y = dx*c+dy*s-cx, dx*s-dy*c-cy
        if not (math.isfinite(x) and math.isfinite(y)):
            return False
        if math.hypot(max(abs(x)-hx, 0.), max(abs(y)-hy, 0.)) <= radius:
            return False
        if previous is not None:
            ax, ay = previous
            vx, vy = x-ax, y-ay
            length2 = vx*vx+vy*vy
            # If a segment passes through the bus, reject even when neither
            # sampled endpoint is nearby. Test the intersection of axis slabs.
            enter, leave = 0., 1.
            for a, v, h in ((ax,vx,hx), (ay,vy,hy)):
                if abs(v) < 1e-12:
                    if abs(a) > h:
                        enter, leave = 1., 0.
                        break
                else:
                    t0, t1 = sorted(((-h-a)/v, (h-a)/v))
                    enter, leave = max(enter,t0), min(leave,t1)
            if enter <= leave:
                return False
            if length2:
                for bx in (-hx, hx):
                    for by in (-hy, hy):
                        t = min(1., max(0., ((bx-ax)*vx+(by-ay)*vy)/length2))
                        if math.hypot(ax+t*vx-bx, ay+t*vy-by) <= radius:
                            return False
        previous = x,y
    return previous is not None
