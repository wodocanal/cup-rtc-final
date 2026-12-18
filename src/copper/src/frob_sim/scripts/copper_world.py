#!/usr/bin/env python3
"""Generate the Copper start/finish cell. Dimensions are in metres."""

from pathlib import Path
import random
import secrets

import cv2


MARKER_DICTIONARY = cv2.aruco.DICT_4X4_50
CELL = 0.80
BUTTON_CELL_LENGTH = CELL
MAGNET_LENGTH = 2 * CELL
FIELD_WIDTH = 5 * CELL
FIELD_LENGTH = BUTTON_CELL_LENGTH + MAGNET_LENGTH
FIELD_X_MIN = -BUTTON_CELL_LENGTH / 2
FIELD_X_MAX = FIELD_X_MIN + FIELD_LENGTH
STATION_X = (-0.30, -0.10, 0.10, 0.30)
WALL_Y = CELL / 2
MARKER_Z = 0.20
MARKER_SIZE = 0.072


def box(name, xyz, size, color, solid=False):
    pose = " ".join(f"{v:.6f}" for v in xyz) + " 0 0 0"
    dims = " ".join(f"{v:.6f}" for v in size)
    geom = f"<geometry><box><size>{dims}</size></box></geometry>"
    material = f"<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse><specular>0 0 0 1</specular></material>"
    visual = f'<visual name="{name}"><pose>{pose}</pose>{geom}{material}</visual>'
    if solid:
        visual += (
            f'<collision name="{name}_shape"><pose>{pose}</pose>{geom}</collision>'
        )
    return visual


def wall(side, ids):
    """Image columns point +X at the north wall and -X at the south wall."""
    pieces = [
        box(
            "board",
            (0, side * (WALL_Y + 0.009), 0.146),
            (BUTTON_CELL_LENGTH, 0.018, 0.292),
            "0.68 0.43 0.23",
            True,
        )
    ]
    dictionary = cv2.aruco.getPredefinedDictionary(MARKER_DICTIONARY)
    for i, (x, marker_id) in enumerate(zip(STATION_X, ids)):
        prefix = f"station_{i + 1}"
        # True raster from OpenCV, with one white cell of print margin.
        bits = cv2.aruco.generateImageMarker(dictionary, marker_id, 6)
        pitch = MARKER_SIZE / len(bits)
        pieces.append(
            box(
                prefix + "_paper",
                (x, side * (WALL_Y - 0.001), MARKER_Z),
                (MARKER_SIZE + 2 * pitch, 0.002, MARKER_SIZE + 2 * pitch),
                "0.98 0.98 0.98",
            )
        )
        for row, values in enumerate(bits):
            # Contiguous dark runs share a single face to avoid rendering seams.
            col = 0
            while col < len(values):
                if values[col]:
                    col += 1
                    continue
                end = col + 1
                while end < len(values) and not values[end]:
                    end += 1
                px = x + side * ((col + end) / 2 - len(values) / 2) * pitch
                pz = MARKER_Z + ((len(bits) - 1) / 2 - row) * pitch
                pieces.append(
                    box(
                        f"{prefix}_{row}_{col}",
                        (px, side * (WALL_Y - 0.0023), pz),
                        ((end - col) * pitch, 0.0005, pitch),
                        "0.008 0.008 0.008",
                    )
                )
                col = end
        # Figure 1: the red pushbuttons are mounted on the floor, below each label.
        button_y = side * (WALL_Y - 0.050)
        pieces.append(
            box(
                prefix + "_foot",
                (x, button_y, 0.009),
                (0.061, 0.061, 0.018),
                "0.19 0.18 0.17",
                True,
            )
        )
        pose = f"{x} {button_y} .026 0 0 0"
        cylinder = "<geometry><cylinder><radius>.023</radius><length>.017</length></cylinder></geometry>"
        pieces.append(
            f'<visual name="{prefix}_cap"><pose>{pose}</pose>{cylinder}<material><ambient>.88 .025 .018 1</ambient><diffuse>.88 .025 .018 1</diffuse></material></visual><collision name="{prefix}_cap_shape"><pose>{pose}</pose>{cylinder}</collision>'
        )
    return (
        '<model name="wall_'
        + ("north" if side == 1 else "south")
        + '"><static>true</static><link name="board">'
        + "".join(pieces)
        + "</link></model>"
    )


def field():
    # The 0.8 m button cell projects from the entrance of the 4 m-wide field.
    pieces = [
        box("button_cell", (0, 0, -0.04), (0.80, 0.80, 0.08), ".15 .16 .17", True),
        # A flush apron supports the outside wheels during the endpoint turn.
        box("turn_apron", (-0.46, 0, -0.041), (0.12, CELL, 0.08), ".13 .14 .15", True),
        box("plant_floor", (FIELD_X_MAX - MAGNET_LENGTH / 2, 0, -0.04), (MAGNET_LENGTH, FIELD_WIDTH, 0.08), ".15 .16 .17", True),
    ]
    for i in range(2):
        for j in (0, 1, 3, 4):
            x, y = CELL * (1 + i), CELL * (j - 2)
            pieces.append(
                box(
                    f"bath_{i}_{j}", (x, y, 0.004), (0.795, 0.795, 0.008), ".20 .22 .24"
                )
            )
            # Six anode/cathode pairs, with two independently represented rows.
            for k in range(12):
                color = ".73 .32 .15" if k % 2 == 0 else ".51 .54 .55"
                for r in (-1, 1):
                    pieces.append(
                        box(
                            f"plate_{i}_{j}_{k}_{r}",
                            (x + (k - 5.5) * 0.05, y + r * 0.192, 0.0205),
                            (0.025, 0.37, 0.025),
                            color,
                        )
                    )
    pieces.append(
        box("far_wall", (FIELD_X_MAX + 0.01, 0, 0.146), (0.02, FIELD_WIDTH, 0.292), ".68 .43 .23", True)
    )
    return (
        '<model name="electrolysis_field"><static>true</static><link name="floor">'
        + "".join(pieces)
        + "</link></model>"
    )


GUI = """<gui>
  <plugin filename="MinimalScene" name="Copper arena"><gz-gui><title>Copper arena</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
  <engine>ogre2</engine><scene>scene</scene><ambient_light>0.8 0.8 0.8</ambient_light><background_color>0.21 0.24 0.27</background_color><camera_pose>-1.6 -2.0 4.0 0 0.92 0.70</camera_pose></plugin>
  <plugin filename="GzSceneManager" name="Scene Manager"/>
  <plugin filename="InteractiveViewControl" name="Interactive view control"/>
  <plugin filename="WorldControl" name="World control"><gz-gui><property type="string" key="state">floating</property><property type="bool" key="showTitleBar">false</property><property type="double" key="width">140</property><property type="double" key="height">64</property><anchors target="window"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors></gz-gui></plugin>
</gui>"""


def generate_world(output_path, mesh_path, seed=None):
    """Write self-contained field geometry and return the seed for replay."""
    from copper_robot import robot_sdf

    seed = secrets.randbits(32) if seed is None else int(seed)
    ids = list(range(1, 9))
    random.Random(seed).shuffle(ids)
    plugins = "".join(
        f'<plugin filename="gz-sim-{lib}-system" name="gz::sim::systems::{name}">{opts}</plugin>'
        for lib, name, opts in [
            ("physics", "Physics", ""),
            ("user-commands", "UserCommands", ""),
            ("scene-broadcaster", "SceneBroadcaster", ""),
            ("sensors", "Sensors", "<render_engine>ogre2</render_engine>"),
            ("imu", "Imu", ""),
        ]
    )
    scene = "<scene><ambient>.85 .85 .85 1</ambient><background>.21 .24 .27 1</background><shadows>false</shadows></scene>"
    sun = '<light type="directional" name="daylight"><pose>0 0 4 0 0 0</pose><diffuse>.55 .55 .55 1</diffuse><specular>.05 .05 .05 1</specular><direction>.2 .15 -1</direction></light>'
    sdf = (
        f'<?xml version="1.0"?><sdf version="1.9"><world name="copper">{plugins}'
        '<physics name="copper_physics" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>'
        f"{scene}{sun}{GUI}{field()}{wall(1, ids[:4])}{wall(-1, ids[4:])}{robot_sdf(mesh_path)}</world></sdf>"
    )
    Path(output_path).write_text(sdf, encoding="utf-8")
    return seed
