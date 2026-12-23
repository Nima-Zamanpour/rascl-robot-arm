"""The indexed plate: a grid of squares, each with its own ArUco marker.

A camera that sees a few markers knows where it is relative to the plate, so it
needs no calibration against the arm. Squares are named like on a chess board:
columns A to O along x, rows 1 to 9 along y.
"""

import cv2
import numpy as np

SQUARE = 0.040                  # metres, the size of a cube
MARKER = 0.030
COLUMNS, ROWS = 15, 9
CORNER = (-0.30, -0.08)         # outer corner of square A1, plate frame (metres)
SIZE = (COLUMNS * SQUARE, ROWS * SQUARE)
CENTRE = (CORNER[0] + SIZE[0] / 2.0, CORNER[1] + SIZE[1] / 2.0)
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
CELLS = 6                       # 4x4 code and a black border


def square_centre(name: str) -> np.ndarray:
    """Centre of a square such as 'B3' in the plate frame (metres)."""
    column, row = ord(name[0].upper()) - ord('A'), int(name[1:]) - 1
    if not (0 <= column < COLUMNS and 0 <= row < ROWS):
        raise ValueError(f'no square {name!r} on the plate')
    return np.array(CORNER) + SQUARE * np.array([column + 0.5, row + 0.5])


def square_name(position) -> str:
    """Name of the square at a position, or '-' next to the plate."""
    column, row = np.floor((np.asarray(position[:2]) - CORNER) / SQUARE + 1e-9).astype(int)
    if not (0 <= column < COLUMNS and 0 <= row < ROWS):
        return '-'
    return f'{chr(ord("A") + column)}{row + 1}'


def marker_centre(marker: int) -> np.ndarray:
    row, column = divmod(marker, COLUMNS)
    return np.array(CORNER) + SQUARE * np.array([column + 0.5, row + 0.5])


def marker_corners(marker: int) -> np.ndarray:
    """Corners of a marker in the plate frame, in the order OpenCV reports them."""
    offsets = MARKER / 2.0 * np.array([[-1, 1], [1, 1], [1, -1], [-1, -1]])
    return np.column_stack([marker_centre(marker) + offsets, np.zeros(4)])


def marker_cells(marker: int) -> np.ndarray:
    """Black (True) and white cells of a marker; the first row is at the +y side."""
    return cv2.aruco.generateImageMarker(DICTIONARY, marker, CELLS) == 0


def draw(pixels_per_metre: int = 4000) -> np.ndarray:
    """The plate as a printable grey image, +x to the right and +y up."""
    def pixel(position):
        return np.rint((np.asarray(position) - CORNER) * pixels_per_metre).astype(int)

    height, width = round(SIZE[1] * pixels_per_metre), round(SIZE[0] * pixels_per_metre)
    image = np.full((height, width), 255, np.uint8)
    # Only crosses at the corners: full grid lines would form a second square around
    # each marker, and the marker detection then misses many of them.
    arm = round(0.004 * pixels_per_metre)
    for column in range(COLUMNS + 1):
        for row in range(ROWS + 1):
            x = round(column * SQUARE * pixels_per_metre)
            y = round(row * SQUARE * pixels_per_metre)
            cv2.line(image, (x - arm, y), (x + arm, y), 150, 2)
            cv2.line(image, (x, y - arm), (x, y + arm), 150, 2)
    size = round(MARKER * pixels_per_metre)
    for marker in range(COLUMNS * ROWS):
        x, y = pixel(marker_centre(marker) + np.array([-MARKER, MARKER]) / 2.0)
        top = height - y
        image[top:top + size, x:x + size] = cv2.aruco.generateImageMarker(
            DICTIONARY, marker, size)
    return image
