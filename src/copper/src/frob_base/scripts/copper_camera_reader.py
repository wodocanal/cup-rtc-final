#!/usr/bin/env python3
"""Write fresh ArUco observations for the physical Copper mission."""
import collections
import json
import os
import time
import cv2 as cv

cv.setNumThreads(1)
camera = cv.VideoCapture('/dev/v4l/by-id/usb-HX-220104_Integrated_Camera-video-index0', cv.CAP_V4L2)
camera.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*'MJPG'))
camera.set(cv.CAP_PROP_FRAME_WIDTH, 1280)
camera.set(cv.CAP_PROP_FRAME_HEIGHT, 720)
dictionary = cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50)
counts = collections.Counter()

while True:
    ok, image = camera.read()
    if not ok:
        time.sleep(.05)
        continue
    corners, ids, _ = cv.aruco.detectMarkers(image, dictionary)
    centers = {}
    if ids is not None:
        for marker_id, corner in zip(ids.flatten(), corners):
            centers[str(int(marker_id))] = float(corner.reshape(4, 2)[:, 0].mean() / image.shape[1] * 2 - 1)
            counts[str(int(marker_id))] += 1
    now = time.monotonic()
    data = {'t': now, 'ids': [int(i) for i in centers],
            'dictionary': 'DICT_4X4_50', 'centers': centers,
            'counts': dict(counts)}
    with open('/tmp/frob-camera-state.tmp', 'w') as stream:
        json.dump(data, stream)
    os.replace('/tmp/frob-camera-state.tmp', '/tmp/frob-camera-state.json')
    if centers:
        cv.aruco.drawDetectedMarkers(image, corners, ids)
    cv.imwrite('/tmp/frob-marker-frame.jpg', image)
