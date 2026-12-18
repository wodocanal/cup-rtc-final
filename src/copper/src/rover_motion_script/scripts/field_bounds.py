"""Odometric limits for scanning the 0.8 m button cell from a centred start."""

import math


class FieldBounds:
    HALF_CELL = 0.40
    # Distance from robot centre to the outermost wheel corner during a turn.
    TURN_RADIUS = math.hypot(0.160 / 2 + 0.050, 0.204 / 2 + 0.046 / 2)

    def __init__(self, start_x, start_y, start_yaw, margin_m=0.04):
        if not all(map(math.isfinite, (start_x, start_y, start_yaw, margin_m))):
            raise ValueError('Координаты старта и запас до края должны быть конечными')
        self.limit = self.HALF_CELL - self.TURN_RADIUS - margin_m
        if margin_m < 0 or self.limit <= 0:
            raise ValueError('Запас до края не помещается в клетку')
        self.aisle_end = self.limit
        self.start_x = start_x
        self.start_y = start_y
        self.start_yaw = start_yaw
        self.c = math.cos(start_yaw)
        self.s = math.sin(start_yaw)

    def position(self, x, y):
        """Robot centre in the field frame (+x points down the outbound aisle)."""
        dx, dy = x - self.start_x, y - self.start_y
        return dx * self.c + dy * self.s, -dx * self.s + dy * self.c

    def turn_clearance(self, x, y):
        """Signed spare distance for turning. The traversed aisle continues on +x."""
        fx, fy = self.position(x, y)
        return min(self.limit + fx, self.limit - abs(fy))

    def remaining(self, x, y, travel_yaw):
        """Signed distance along the scan ray to the inset cell boundary.

        The return trip leaves the rover at the entrance (+x). It may enter
        through that edge along the previously traversed aisle. The opposite
        end and the two lateral edges have no assumed support beyond them.
        The return scan may reach its recorded entrance pose on the aisle side.
        """
        if not all(map(math.isfinite, (x, y, travel_yaw))):
            return 0.0
        fx, fy = self.position(x, y)
        clearance = self.turn_clearance(x, y)
        if clearance < 0:
            return clearance
        angle = travel_yaw - self.start_yaw
        vx, vy = math.cos(angle), math.sin(angle)
        if fx > self.aisle_end and vx >= -1e-6:
            return 0.0
        distances = []
        for coordinate, velocity, upper in ((fx, vx, self.aisle_end), (fy, vy, self.limit)):
            if abs(velocity) > 1e-6:
                edge = upper if velocity > 0 else -self.limit
                distances.append((edge - coordinate) / velocity)
        return min(distances)
