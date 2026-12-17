import math

from megapolis.city_odometry import anchor, body_delta, project
from megapolis.city_odometry import vision_blocker


def test_empty_detection_frame_is_live_but_disconnected_camera_blocks():
    empty = (100., {'detections': []})
    assert vision_blocker(empty, 101.) == ''
    assert vision_blocker(empty, 110.)
    assert vision_blocker(None, 100.)


def test_odom_delta_is_projected_into_calibrated_map():
    a = anchor(
        {'x': 10.0, 'y': 20.0, 'yaw': math.pi / 2},
        {'x': 4.0, 'y': -3.0, 'yaw': 0.0},
    )
    pose = project(a, {'x': 5.0, 'y': -3.0, 'yaw': .2})
    assert math.isclose(pose['x'], 10.0, abs_tol=1e-9)
    assert math.isclose(pose['y'], 21.0, abs_tol=1e-9)
    assert math.isclose(pose['yaw'], math.pi / 2 + .2, abs_tol=1e-9)


def test_body_delta_uses_current_heading():
    forward, left = body_delta(
        {'x': 1.0, 'y': 2.0, 'yaw': math.pi / 2},
        {'x': 1.0, 'y': 3.0, 'yaw': math.pi / 2},
    )
    assert math.isclose(forward, 1.0, abs_tol=1e-9)
    assert math.isclose(left, 0.0, abs_tol=1e-9)
