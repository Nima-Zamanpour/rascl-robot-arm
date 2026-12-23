"""Check the detector on pictures drawn with a known camera pose."""

import math

import cv2
import numpy as np
import pytest
from rascl_vision import plate
from rascl_vision.detector import CubeDetector, View, _corners, wrap_quarter

MATRIX = np.array([[420.0, 0.0, 319.5], [0.0, 420.0, 239.5], [0.0, 0.0, 1.0]])
RGB = {'blue': (38, 125, 224), 'orange': (245, 115, 48), 'green': (0, 184, 148)}
FACES = ((0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7), (4, 5, 6, 7))


def looking_at(target, distance=0.24, tilt=0.3, heading=0.4):
    """View from above onto a point of the plate."""
    forward = np.array([math.sin(tilt) * math.cos(heading), math.sin(tilt) * math.sin(heading),
                        -math.cos(tilt)])
    right = np.cross(forward, [math.cos(heading), math.sin(heading), 0.0])
    right /= np.linalg.norm(right)
    rotation = np.array([right, np.cross(forward, right), forward])
    position = np.array([*target, 0.0]) - distance * forward
    return View(rotation, -rotation @ position, 0)


def picture(view, cubes):
    """Draw the plate and cubes (colour, x, y, yaw) as the camera would see them."""
    detector = CubeDetector(MATRIX)
    printed = plate.draw(4000)
    height, width = printed.shape
    (x, y), (w, h) = plate.CORNER, plate.SIZE
    outline = detector.project(
        view, np.array([[x, y + h, 0], [x + w, y + h, 0], [x + w, y, 0], [x, y, 0]]))
    source = np.array([[0, 0], [width, 0], [width, height], [0, height]], np.float32) - 0.5
    warp = cv2.getPerspectiveTransform(source.astype(np.float32), outline.astype(np.float32))
    image = cv2.cvtColor(cv2.warpPerspective(
        printed, warp, (640, 480), flags=cv2.INTER_AREA, borderValue=128), cv2.COLOR_GRAY2RGB)
    for colour, *pose in cubes:
        corners = _corners(*pose)
        pixels = detector.project(view, corners)
        for index, face in enumerate(FACES):
            shade = 1.0 if index == 4 else 0.5
            outward = corners[list(face)].mean(axis=0) - corners.mean(axis=0)
            if outward @ (view.camera_position - corners[face[0]]) > 0:
                cv2.fillConvexPoly(image, np.rint(pixels[list(face)] * 16).astype(np.int32),
                                   [shade * value for value in RGB[colour]], cv2.LINE_AA, 4)
    return image


def test_squares_have_names():
    assert plate.square_name(plate.square_centre('A1')) == 'A1'
    assert plate.square_name(plate.square_centre('O9')) == 'O9'
    np.testing.assert_allclose(plate.square_centre('M2'), (0.20, -0.02))
    assert plate.square_name((1.0, 0.0)) == '-'
    with pytest.raises(ValueError):
        plate.square_centre('P1')


def test_every_marker_is_where_its_number_says():
    corners, ids, _ = cv2.aruco.ArucoDetector(plate.DICTIONARY).detectMarkers(plate.draw(1500))
    assert sorted(ids.ravel()) == list(range(plate.COLUMNS * plate.ROWS))
    for marker, points in zip(ids.ravel(), corners):
        x, y = points.reshape(4, 2)[0] / 1500.0            # the first corner in the picture
        expected = plate.marker_corners(int(marker))[0]
        np.testing.assert_allclose(
            (plate.CORNER[0] + x, plate.CORNER[1] + plate.SIZE[1] - y), expected[:2], atol=0.001)


def test_camera_finds_its_own_position():
    for target, heading in (((-0.1, 0.1), 0.4), ((0.1, 0.15), 2.0), ((0.0, 0.05), -1.0)):
        view = looking_at(target, heading=heading)
        found = CubeDetector(MATRIX).locate_camera(picture(view, []))
        np.testing.assert_allclose(found.camera_position, view.camera_position, atol=0.002)


@pytest.mark.parametrize('degrees', [-40, -15, 0, 10, 30, 45])
def test_cube_position_and_angle(degrees):
    yaw = math.radians(degrees)
    view = looking_at((-0.10, 0.12))
    truth = [('blue', -0.13, 0.10, yaw), ('green', -0.05, 0.13, 0.3)]
    _, cubes = CubeDetector(MATRIX).detect(picture(view, truth))
    found = {cube.colour: cube for cube in cubes}
    assert set(found) == {'blue', 'green'}
    for colour, x, y, angle in truth:
        assert math.hypot(found[colour].x - x, found[colour].y - y) < 0.0015
        assert abs(wrap_quarter(found[colour].yaw - angle)) < math.radians(1.5)


def test_partly_hidden_cube_and_missing_plate_are_not_reported():
    view = looking_at((-0.10, 0.12))
    image = picture(view, [('orange', -0.10, 0.12, 0.2)])
    detector = CubeDetector(MATRIX)
    assert len(detector.detect(image)[1]) == 1
    x, y = detector.project(view, [[-0.10, 0.12, 0.04]])[0]
    covered = image.copy()
    covered[:, int(x):] = 90
    assert detector.detect(covered)[1] == []
    assert detector.detect(np.full((480, 640, 3), 200, np.uint8)) == (None, [])
