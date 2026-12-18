#!/usr/bin/env python3
"""Exercise mission callbacks with synthetic images of the SDF and planar wall rays."""

import argparse
import math
from pathlib import Path
import random
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import copper_mission as mission
import copper_world as world
from rclpy.node import Node
from geometry_msgs.msg import Twist


def marker_faces(side, ids):
    faces = []
    model = ET.fromstring(world.wall(side, ids))
    for visual in model.findall(".//visual"):
        name = visual.get("name")
        if not name.startswith("station") or name.endswith(("_cap", "_foot")):
            continue
        x, y, z, *_ = map(float, visual.findtext("pose").split())
        w, depth, h = map(float, visual.findtext("geometry/box/size").split())
        face = [
            (x + a * w / 2, y - side * depth / 2, z + b * h / 2)
            for a, b in [(-1, 1), (1, 1), (1, -1), (-1, -1)]
        ]
        faces.append((face, 250 if name.endswith("_paper") else 8))
    return faces


def camera(pose, faces):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    image = np.full((480, 640), 155, np.uint8)
    focal = 320 / math.tan(1.25 / 2)
    for face, color in faces:
        wx, wy, wz = np.asarray(face).T
        depth = (wx - x) * c + (wy - y) * s - 0.17
        if min(depth) < 0.025:
            continue
        right = (wx - x) * s - (wy - y) * c
        pixels = np.transpose(
            [320 + focal * right / depth, 240 - focal * (wz - 0.20) / depth]
        )
        cv2.fillConvexPoly(image, np.rint(pixels).astype("int32"), color)
    return image


def scan(pose):
    x, y, yaw = pose
    x += 0.162 * math.cos(yaw)
    y += 0.162 * math.sin(yaw)
    angle = -math.pi + np.arange(720) * math.tau / 720
    # The physical laser has roll=pi and yaw=pi; the deployed rear mask is +/-74 deg.
    directions = yaw + math.pi - angle
    dx, dy = np.cos(directions), np.sin(directions)
    ranges = np.full(720, np.inf)
    for wy in (-world.WALL_Y, world.WALL_Y):
        distance = np.divide(
            wy - y, dy, out=np.full(720, np.inf), where=abs(dy) > 1e-10
        )
        with np.errstate(invalid="ignore"):
            keep = (
                (distance > 0.05)
                & (abs(x + distance * dx) < 0.4)
                & (abs(angle) > math.radians(74))
            )
        ranges[keep] = np.minimum(ranges[keep], distance[keep])
    with np.errstate(divide="ignore", invalid="ignore"):
        distance = (world.FIELD_X_MAX - x) / dx
        hit = ((distance > .05) & (abs(y + distance * dy) < world.FIELD_WIDTH / 2)
               & (abs(angle) > math.radians(74)))
        ranges[hit] = np.minimum(ranges[hit], distance[hit])
    return ranges


def run(seed):
    ids = list(range(1, 9))
    random.Random(seed).shuffle(ids)
    faces = marker_faces(1, ids[:4]) + marker_faces(-1, ids[4:])
    with (
        patch.object(Node, "__init__", return_value=None),
        patch.object(Node, "create_publisher", side_effect=lambda *a, **k: Mock()),
        patch.object(
            Node,
            "declare_parameter",
            side_effect=lambda name, v: SimpleNamespace(value=v),
        ),
        patch.object(Node, "create_timer"),
        patch.object(Node, "create_subscription"),
    ):
        app = mission.CopperMission()
    states = []
    command = Twist()

    def capture(msg):
        nonlocal command
        command = msg

    app.cmd.publish.side_effect = capture
    app.get_logger = lambda: Mock()
    pose = np.zeros(3)
    dt = 0.05
    for step in range(2400):
        t = step * dt
        app.now = lambda: t
        header = SimpleNamespace(
            stamp=SimpleNamespace(sec=step // 20, nanosec=(step % 20) * 50_000_000)
        )
        x, y, yaw = pose
        app.odom(
            SimpleNamespace(
                header=header,
                pose=SimpleNamespace(
                    pose=SimpleNamespace(
                        position=SimpleNamespace(x=x, y=y),
                        orientation=SimpleNamespace(
                            x=0, y=0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)
                        ),
                    )
                ),
                twist=SimpleNamespace(twist=SimpleNamespace(angular=command.angular)),
            )
        )
        if step % 2 == 0:
            gray = camera(pose, faces)
            app.image(
                SimpleNamespace(
                    header=header,
                    width=640,
                    height=480,
                    encoding="mono8",
                    step=640,
                    data=gray,
                )
            )
            app.scan(
                SimpleNamespace(
                    header=header,
                    ranges=scan(pose),
                    range_min=0.05,
                    range_max=8,
                    angle_min=-math.pi,
                    angle_increment=math.tau / 720,
                )
            )
        app.tick()
        if not states or states[-1][1] != app.phase:
            states.append((t, app.phase, app.target, round(x, 3), round(y, 3)))
        if app.phase in ("DONE", "FAILED"):
            break
        u, v, w = command.linear.x, command.linear.y, command.angular.z
        pose += dt * np.array(
            [
                u * math.cos(yaw) - v * math.sin(yaw),
                u * math.sin(yaw) + v * math.cos(yaw),
                w,
            ]
        )
    print(seed, ids, states, app.reason, flush=True)
    assert app.phase == "DONE" and app.completed == {2, 4}
    far_stop = next(row for row in states if row[1] == "RECON_BACK")
    assert abs(world.FIELD_X_MAX - far_stop[3] - .308 - .20) < .005
    for target in (2, 4):
        hold = next(i for i, row in enumerate(states) if row[1:3] == ("HOLD", target))
        assert states[hold + 1][0] - states[hold][0] >= 1.0 - 1e-8


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seed", nargs="*", type=int, default=[0, 7, 12])
    for seed in parser.parse_args().seed:
        run(seed)
