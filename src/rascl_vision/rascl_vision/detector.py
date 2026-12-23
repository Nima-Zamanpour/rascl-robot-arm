"""Locate the camera on the indexed plate, then the cubes in front of it.

1. The markers in the image give the camera pose relative to the plate.
2. Colour separates the cubes from the grey plate.
3. A cube of known size standing on the plate has only three unknowns: x, y and
   rotation. They are adjusted until its projected outline matches the image.

No information about the arm is used.
"""

from dataclasses import dataclass
import math

import cv2
import numpy as np

from . import plate

CUBE = 0.040                    # metres
# Hue range of each colour (OpenCV: 0-179).
COLOURS = {'blue': (95, 125), 'orange': (3, 22), 'green': (70, 93)}
MIN_SATURATION, MIN_VALUE = 110, 40
MIN_MARKERS = 4
MIN_AREA = 600                  # pixels
MIN_OVERLAP = 0.93              # between the found and the expected outline


@dataclass
class Cube:
    colour: str
    x: float                    # centre, plate frame (metres)
    y: float
    yaw: float                  # rotation about the vertical, -45 to 45 degrees (rad)
    overlap: float              # quality of the fit, 1 is perfect


@dataclass
class View:
    rotation: np.ndarray        # plate frame -> camera frame
    translation: np.ndarray
    markers: int

    @property
    def camera_position(self) -> np.ndarray:
        return -self.rotation.T @ self.translation


def wrap_quarter(angle: float) -> float:
    """A cube looks the same after a quarter turn: map to -45..45 degrees."""
    return (angle + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0


def _corners(x, y, yaw):
    half = CUBE / 2.0
    c, s = math.cos(yaw) * half, math.sin(yaw) * half
    base = np.array([[c - s, s + c], [-c - s, -s + c], [-c + s, -s - c], [c + s, s - c]])
    return np.array([[x + dx, y + dy, z] for z in (0.0, CUBE) for dx, dy in base])


class CubeDetector:
    def __init__(self, camera_matrix):
        self.matrix = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.markers = cv2.aruco.ArucoDetector(plate.DICTIONARY, parameters)

    def locate_camera(self, image) -> View | None:
        """Camera pose from the plate markers, or None if too few are visible."""
        corners, ids, _ = self.markers.detectMarkers(cv2.cvtColor(image, cv2.COLOR_RGB2GRAY))
        known = [(marker, points.reshape(4, 2)) for marker, points in zip(
            [] if ids is None else np.ravel(ids), corners) if marker < plate.COLUMNS * plate.ROWS]
        if len(known) < MIN_MARKERS:
            return None
        world = np.vstack([plate.marker_corners(int(marker)) for marker, _ in known])
        pixels = np.vstack([points for _, points in known]).astype(float)
        # All points lie in one plane, where general pose solvers are unreliable:
        # reject outliers with a homography and use the solver for planar targets.
        _, good = cv2.findHomography(world[:, :2], pixels, cv2.RANSAC, 3.0)
        if good is None or good.sum() < 4 * MIN_MARKERS:
            return None
        world, pixels = world[good.ravel() == 1], pixels[good.ravel() == 1]
        found, rotation, translation = cv2.solvePnP(
            world, pixels, self.matrix, None, flags=cv2.SOLVEPNP_IPPE)
        if not found:
            return None
        rotation, translation = cv2.solvePnPRefineLM(
            world, pixels, self.matrix, None, rotation, translation)
        return View(cv2.Rodrigues(rotation)[0], translation.ravel(), len(known))

    def project(self, view, points) -> np.ndarray:
        camera = np.asarray(points) @ view.rotation.T + view.translation
        pixels = camera @ self.matrix.T
        return pixels[:, :2] / pixels[:, 2:]

    def _on_plane(self, view, pixel, height):
        """Point at a given height above the plate that is seen at a pixel."""
        ray = view.rotation.T @ np.linalg.solve(self.matrix, [*pixel, 1.0])
        origin = view.camera_position
        return (origin + ray * (height - origin[2]) / ray[2])[:2]

    def outline(self, view, cube) -> np.ndarray:
        """Expected outline of a cube in the image."""
        corners = self.project(view, _corners(cube[0], cube[1], cube[2]))
        return cv2.convexHull(corners.astype(np.float32)).reshape(-1, 2)

    def _fit(self, view, contour):
        """x, y and yaw whose outline matches the contour, and the overlap."""
        moments = cv2.moments(contour)
        middle = (moments['m10'] / moments['m00'], moments['m01'] / moments['m00'])
        points = contour.reshape(-1, 2).astype(float)
        points = points[::max(1, len(points) // 120)]
        start = self._on_plane(view, middle, CUBE / 2.0)

        def distances(guess):
            hull = self.outline(view, guess)
            following = np.roll(hull, -1, axis=0) - hull
            offsets = points[:, None] - hull[None]
            along = np.clip((offsets * following).sum(-1) / (following**2).sum(-1), 0.0, 1.0)
            return np.linalg.norm(offsets - along[..., None] * following, axis=-1).min(axis=1)

        def refine(guess):
            guess = np.array(guess)
            step = np.array([1e-5, 1e-5, 1e-4])
            for _ in range(15):
                error = distances(guess)
                jacobian = np.column_stack([
                    (distances(guess + step * axis) - error) / step[i]
                    for i, axis in enumerate(np.eye(3))])
                change = np.linalg.lstsq(jacobian, -error, rcond=None)[0]
                change = np.clip(change, [-0.01, -0.01, -0.2], [0.01, 0.01, 0.2])
                guess += change
                if np.abs(change).max() < 1e-5:
                    break
            return np.square(distances(guess)).mean(), guess

        _, best = min(
            (refine((*start, math.radians(angle))) for angle in (-45.0, -22.5, 0.0, 22.5)),
            key=lambda result: result[0])
        return best, self._overlap(view, best, contour)

    def _overlap(self, view, guess, contour):
        hull = np.rint(self.outline(view, guess)).astype(np.int32).reshape(-1, 1, 2)
        x, y, w, h = cv2.boundingRect(np.vstack([hull, contour]))
        masks = []
        for shape in (hull, contour):
            mask = np.zeros((h, w), np.uint8)
            cv2.fillPoly(mask, [shape - (x, y)], 1)
            masks.append(mask)
        return float((masks[0] & masks[1]).sum() / max((masks[0] | masks[1]).sum(), 1))

    def detect(self, image) -> tuple:
        """Camera view and the cubes that are completely visible in an RGB image."""
        view = self.locate_camera(image)
        if view is None:
            return None, []
        hue, saturation, value = cv2.split(cv2.cvtColor(image, cv2.COLOR_RGB2HSV))
        height, width = hue.shape
        cubes = []
        for colour, (low, high) in COLOURS.items():
            mask = ((hue >= low) & (hue <= high) & (saturation >= MIN_SATURATION)
                    & (value >= MIN_VALUE)).astype(np.uint8)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            for contour in contours:
                x, y, w, h = cv2.boundingRect(contour)
                if (cv2.contourArea(contour) < MIN_AREA or x <= 1 or y <= 1
                        or x + w >= width - 1 or y + h >= height - 1):
                    continue
                (cx, cy, yaw), overlap = self._fit(view, contour)
                if overlap >= MIN_OVERLAP:
                    cubes.append(Cube(colour, float(cx), float(cy), wrap_quarter(yaw), overlap))
        return view, cubes

    def annotate(self, image, view, cubes) -> np.ndarray:
        """Draw what was found into a copy of the image."""
        image = image.copy()
        if view is None:
            cv2.putText(image, 'plate not found', (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (220, 30, 30), 2, cv2.LINE_AA)
            return image
        for cube in cubes:
            corners = np.rint(self.project(
                view, _corners(cube.x, cube.y, cube.yaw))).astype(np.int32)
            cv2.polylines(image, [corners[4:]], True, (255, 255, 0), 2, cv2.LINE_AA)
            hull = np.rint(self.outline(view, (cube.x, cube.y, cube.yaw))).astype(np.int32)
            cv2.polylines(image, [hull], True, (255, 255, 0), 2, cv2.LINE_AA)
            text = (f'{cube.colour} {plate.square_name((cube.x, cube.y))} '
                    f'{math.degrees(cube.yaw):+.0f} deg')
            (width, height), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.95, 2)
            left, top = hull.min(axis=0)
            left = int(np.clip(left, 6, max(image.shape[1] - width - 6, 6)))
            top = int(max(top - 14, height + 8))
            cv2.rectangle(image, (left - 6, top - height - 6), (left + width + 6, top + 8),
                          (30, 30, 30), cv2.FILLED)
            cv2.putText(image, text, (left, top), cv2.FONT_HERSHEY_SIMPLEX, 0.95,
                        (255, 255, 0), 2, cv2.LINE_AA)
        return image
