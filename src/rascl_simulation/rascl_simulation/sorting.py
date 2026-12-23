"""Find, square up and sort cubes with the camera on the arm.

``sort_cubes`` contains the whole procedure but no ROS and no simulation. It is a
generator that yields what the robot should do next and receives the result:

    Look()       -> cubes seen from the current position
    Move(points) -> gripper position afterwards, from the ready opening (rad)

``sort_node`` runs it on the ROS controller, ``trial`` runs it in fast simulation.
"""

from dataclasses import dataclass, replace
import math

import numpy as np
from rascl_vision.detector import wrap_quarter

from . import footprint
from .arm_model import CUBE_SIZE, gripper_angles, solve
from .motion import joint_trajectory, polar
from .nudging import (
    SAFE_HEIGHT, NudgeTable, grip_error, nudge_waypoints, shove_waypoints)

GOALS = {'blue': 'M2', 'orange': 'M4', 'green': 'L6'}      # squares of the plate
OPEN, GRIP = 0.0, 420.0         # gripper motor, from the ready opening
HOLDING = 395.0                 # with a cube the gripper stalls well before this
VIEW_RADIUS, VIEW_HEIGHT = 0.12, 0.12
VIEW_BEHIND = 0.075             # look at a distant cube from this much closer to the base
SCAN = tuple(math.radians(angle) for angle in (90.0, 130.0, 170.0))
SQUARE = math.radians(3.0)      # accepted angle between cube and gripper
AT_GOAL = 0.015                 # metres
MAX_TURN = math.radians(65.0)   # a cube looks the same after 90 degrees
MAX_NUDGES = 6
MAX_ATTEMPTS = 3                # per cube
MIN_RADIUS, MAX_RADIUS = 0.130, 0.280
EASY_RADIUS = 0.235             # pushes drift outwards, so avoid going beyond this
EASY_AZIMUTH = math.radians(170.0)          # the shoulder ends at about 200 degrees
MIN_GRIPPER_RADIUS, MAX_GRIPPER_RADIUS = 0.110, 0.290
# Pushes to make room: by turning (degrees) or along the arm (metres, outwards positive).
PUSHES = ((0, 0.045), (0, -0.045), (0, 0.030), (0, -0.030),
          (-30, 0), (-15, 0), (15, 0), (30, 0))
MIN_GAIN = 0.005                # metres of extra room that make a shove worthwhile
MIN_AZIMUTH, MAX_AZIMUTH = math.radians(-15.0), math.radians(195.0)
START = (SCAN[0], VIEW_RADIUS, VIEW_HEIGHT, OPEN)


def _point(azimuth, radius) -> np.ndarray:
    return radius * np.array([math.cos(azimuth), math.sin(azimuth)])


@dataclass
class Look:
    """Take a picture and report the cubes in it."""


@dataclass
class Move:
    points: list
    label: str


def start_joints() -> np.ndarray:
    """Posture in which the procedure starts, with the gripper at the ready opening."""
    azimuth, radius, height, _ = START
    return solve((radius * math.cos(azimuth), radius * math.sin(azimuth), height),
                 (0.0, 0.0, -1.0))


def set_down(position, pick_tilt: float, joints):
    """Target that puts a cube flat on ``position`` although the gripper tilts.

    The gripper tilts by a different angle at each distance from the base. A cube
    picked up flat therefore arrives tilted, touches down with one edge and tips
    over that edge when released. Aim beside the goal by the distance it tips.
    """
    half = CUBE_SIZE / 2.0
    position = np.asarray(position, dtype=float)
    distance = np.hypot(*position)
    target, height = position, half
    for _ in range(4):
        joints = solve((*target, height), joints)
        turn = gripper_angles(joints)[1] - pick_tilt
        height = half * (math.cos(turn) + abs(math.sin(turn)))
        tips = math.copysign(half * (1.0 - math.cos(turn) + abs(math.sin(turn))), turn)
        target = position * (1.0 - tips / distance)
    return target, height


class Sorter:
    def __init__(self, goals: dict, log=lambda text: None):
        """``goals`` maps each colour to a position on the plate (metres)."""
        self.goals = {colour: np.asarray(goal, dtype=float) for colour, goal in goals.items()}
        self.joints = start_joints()
        self.log = log
        self.table = NudgeTable()
        self.at = START                 # last waypoint
        self.cubes = {}                 # colour -> last seen cube
        self.placed = {}                # colour -> outline of a cube at its goal
        self.nudges = 0

    # --- movement ---------------------------------------------------------------

    def _go(self, waypoints, label):
        path = [(self.at, 0.1), *waypoints]
        points = joint_trajectory(path, self.joints)
        self.joints, self.at = points[-1].positions[:3], waypoints[-1][0]
        gripper = yield Move(points, label)
        return gripper

    def _travel(self, waypoint, minimum=1.2):
        """Duration of a move at safe height."""
        return max(minimum, abs(waypoint[0] - self.at[0]) / 0.8,
                   abs(waypoint[1] - self.at[1]) / 0.06)

    def _look_from(self, azimuth, label, radius=VIEW_RADIUS):
        view = (azimuth, radius, VIEW_HEIGHT, OPEN)
        yield from self._go([(view, self._travel(view))], label)
        seen = yield Look()
        for cube in seen:
            self.cubes[cube.colour] = cube
        return {cube.colour: cube for cube in seen}

    # --- decisions --------------------------------------------------------------

    def _done(self, cube):
        goal = self.goals.get(cube.colour)
        return goal is None or np.hypot(*(goal - (cube.x, cube.y))) < AT_GOAL

    def _others(self, cube):
        """Outlines of everything the gripper must not touch while handling a cube."""
        return [footprint.cube(other.x, other.y, other.yaw)
                for colour, other in self.cubes.items() if colour != cube.colour] + [
                    outline for colour, outline in self.placed.items() if colour != cube.colour]

    def _can_grip(self, cube, position=None):
        """The open fingers must fit beside the cube without touching another one."""
        outline = footprint.gripper(
            (cube.x, cube.y) if position is None else position, footprint.OPEN_WIDTH)
        return not any(footprint.overlap(outline, other) for other in self._others(cube))

    def _checked(self, cube, waypoints, azimuth, radius):
        """The push and the expected end position, or None if it is not possible."""
        if not (MIN_RADIUS <= radius <= MAX_RADIUS and MIN_AZIMUTH <= azimuth <= MAX_AZIMUTH):
            return None
        after = _point(azimuth, radius)
        start, end = np.array(waypoints[1][0][:2]), np.array(waypoints[2][0][:2])
        if min(start[1], end[1]) < MIN_GRIPPER_RADIUS or max(start[1], end[1]) > MAX_GRIPPER_RADIUS:
            return None
        outlines = [footprint.gripper(_point(*spot), footprint.CLOSED_WIDTH)
                    for spot in np.linspace(start, end, 8)]
        outlines += [footprint.turning_cube(*spot)
                     for spot in np.linspace((cube.x, cube.y), after, 6)[1:]]
        if any(footprint.overlap(outline, other)
               for outline in outlines for other in self._others(cube)):
            return None
        return waypoints, after

    def _turn(self, cube, turn, part=1.0):
        """Push the side of a cube to turn it, all or only part of the way."""
        azimuth, radius, _, _ = polar((cube.x, cube.y), 0.0, 0.0)
        nudge = self.table.lookup(radius, turn)
        waypoints = nudge_waypoints(
            (cube.x, cube.y), 1 if turn > 0.0 else -1, nudge.offset, nudge.shortened(part))
        return self._checked(cube, waypoints, azimuth + part * nudge.shift[1] / radius,
                             radius + part * nudge.shift[0])

    def _shove(self, cube, distance):
        """Move a cube away from the base, or towards it if ``distance`` is negative."""
        azimuth, radius, _, _ = polar((cube.x, cube.y), 0.0, 0.0)
        waypoints = shove_waypoints(
            (cube.x, cube.y), 1 if distance > 0.0 else -1, abs(distance))
        return self._checked(cube, waypoints, azimuth, radius + distance)

    def _plan_nudge(self, cube, error):
        """The best possible push: waypoints and expected end position, or None.

        Prefers to square the cube in one go, if it can be gripped afterwards.
        Otherwise the cube is moved to where that is possible with the next push,
        or at least to where it has more room.
        """
        for part in (1.0, 0.7):
            push = self._squaring_push(cube, error, part)
            if push is not None:
                return push
        room = self._room(cube, (cube.x, cube.y))
        best = None
        for turn, distance in PUSHES:
            if turn:
                push, left = self._turn(cube, math.radians(turn)), error - math.radians(turn)
            else:
                push, left = self._shove(cube, distance), error
            if push is None:
                continue
            left = wrap_quarter(left)
            moved = replace(cube, x=float(push[1][0]), y=float(push[1][1]))
            helps = (self._can_grip(moved) if abs(left) <= SQUARE
                     else self._squaring_push(moved, left, 1.0) is not None)
            gain = self._room(cube, push[1]) - room
            if (helps or gain > MIN_GAIN) and (best is None or (helps, gain) > best[:2]):
                best = (helps, gain, push)
        return None if best is None else best[2]

    def _squaring_push(self, cube, error, part):
        """A push that turns the cube square and leaves room to grip it, or None."""
        for turn in (error, error - math.copysign(math.pi / 2.0, error)):
            if SQUARE < abs(turn) < MAX_TURN:
                push = self._turn(cube, turn, part)
                if push is not None and self._can_grip(cube, push[1]):
                    return push
        return None

    def _room(self, cube, position):
        """Distance to the nearest other cube, less the distance beyond the easy reach."""
        nearest = min([0.12] + [float(np.hypot(*(outline.mean(axis=0) - position)))
                                for outline in self._others(cube)])
        azimuth, radius, _, _ = polar(position, 0.0, 0.0)
        return (nearest - max(0.0, radius - EASY_RADIUS)
                - radius * max(0.0, azimuth - EASY_AZIMUTH))

    def _ready(self, cube, error):
        return abs(error) <= SQUARE and self._can_grip(cube)

    def _next(self, skipped):
        """The cube that is easiest to handle now: square first, then by angle."""
        choices = []
        for cube in self.cubes.values():
            if self._done(cube) or cube.colour in skipped:
                continue
            error = grip_error(cube.x, cube.y, cube.yaw)
            if self._ready(cube, error) or self._plan_nudge(cube, error) is not None:
                choices.append((abs(error), cube.colour))
        return min(choices)[1] if choices else None

    # --- the task ---------------------------------------------------------------

    def _square_up(self, colour):
        """Nudge a cube until the camera confirms that it can be gripped."""
        for _ in range(MAX_NUDGES + 1):
            cube = self.cubes[colour]
            azimuth, radius, _, _ = polar((cube.x, cube.y), 0.0, 0.0)
            seen = yield from self._look_from(
                azimuth, f'look at the {colour} cube', max(VIEW_RADIUS, radius - VIEW_BEHIND))
            if colour not in seen:
                self.log(f'{colour}: lost sight of the cube')
                del self.cubes[colour]
                return None
            cube = seen[colour]
            error = grip_error(cube.x, cube.y, cube.yaw)
            if self._ready(cube, error):
                return cube
            nudge = self._plan_nudge(cube, error)
            if nudge is None:
                self.log(f'{colour}: no room to turn the cube')
                return None
            self.log(f'{colour}: turned by {math.degrees(error):+.0f} deg, nudging it')
            self.nudges += 1
            waypoints, (cube.x, cube.y) = nudge     # look there next
            waypoints[0] = (waypoints[0][0], max(1.5, self._travel(waypoints[0][0])))
            yield from self._go(waypoints, f'nudge the {colour} cube')
        self.log(f'{colour}: still not square after {MAX_NUDGES} nudges')
        return None

    def _pick(self, cube):
        """Grip and lift. Returns whether the fingers hold something."""
        position, half = (cube.x, cube.y), CUBE_SIZE / 2.0
        above = polar(position, SAFE_HEIGHT, OPEN)
        gripper = yield from self._go([
            (above, self._travel(above)),
            (polar(position, half, OPEN), 1.5),
            (polar(position, half, GRIP), 1.5),
        ], f'grip the {cube.colour} cube')
        holding = gripper < HOLDING
        tilt = gripper_angles(self.joints)[1]
        after = GRIP if holding else OPEN
        yield from self._go(
            [(polar(position, SAFE_HEIGHT, after), 1.5)], f'lift the {cube.colour} cube')
        return holding, tilt

    def _place(self, colour, tilt):
        goal = self.goals[colour]
        guess = solve((*goal, 0.03), (0.8 * (polar(goal, 0.0, 0.0)[0] - math.pi / 2.0), 0.5, -0.7))
        target, height = set_down(goal, tilt, guess)
        above = polar(target, SAFE_HEIGHT, GRIP)
        yield from self._go([
            (above, self._travel(above)),
            (polar(target, height, GRIP), 1.8),
            (polar(target, height, OPEN), 1.2),
            (polar(target, SAFE_HEIGHT, OPEN), 1.5),
        ], f'place the {colour} cube')

    def _scan(self):
        self.cubes = {}
        for azimuth in SCAN:
            yield from self._look_from(azimuth, 'scan the plate')
        self.log('found: ' + (', '.join(sorted(self.cubes)) or 'nothing'))

    def run(self):
        """Sort everything. Returns the cubes as last seen by the camera."""
        yield from self._scan()
        failures = {}
        while True:
            skipped = [colour for colour, count in failures.items() if count >= MAX_ATTEMPTS]
            colour = self._next(skipped)
            if colour is None:
                break
            cube = yield from self._square_up(colour)
            if cube is not None:
                holding, tilt = yield from self._pick(cube)
                if holding:
                    yield from self._place(colour, tilt)
                    self.placed[colour] = footprint.turning_cube(*self.goals[colour])
                    del self.cubes[colour]
                    self.log(f'{colour}: placed')
                    continue
                self.log(f'{colour}: the gripper is empty, trying again')
            failures[colour] = failures.get(colour, 0) + 1
            yield from self._scan()
        for colour in sorted(colour for colour in self.cubes if not self._done(self.cubes[colour])):
            self.log(f'{colour}: could not be sorted')

        azimuths = [polar(goal, 0.0, 0.0)[0] for goal in self.goals.values()]
        self.cubes = {}
        yield from self._look_from(float(np.mean(azimuths)), 'check the result')
        return dict(self.cubes)
