"""Docking sequence tests against a simulated robot with this chassis's delays and quirks."""

from collections import deque
from math import copysign, cos, degrees, inf, sin
import random

import pytest

from waypoint_navigation.docking import (
    Detection, Docking, DockingError, DockingParams, FAILED_TO_CONTROL, FAILED_TO_DETECT_DOCK, Pose2D, STOP,
    Target, Tick, clamp, wrap,
)

DT = 0.005  # Physics step, s.
CONTROL_STEPS = 10  # 20 Hz control.
ODOM_STEPS = 20  # 10 Hz ICP odometry.
CAMERA_STEPS = 13  # About 15 Hz detections.
ODOM_DELAY = 0.15
CAMERA_DELAY = 0.08
CAMERA_X = 0.15  # Camera ahead of base_link.


class World:
    """Robot, box and sensors.

    The velocity smoother ramps and deadbands the command. The motors run no slower than their breakaway speed,
    scale speeds by an unknown calibration error, drift sideways while driving and coast to a stop. ICP odometry
    arrives late at 10 Hz. The camera sees the box only within its field of view and beyond its minimum depth.
    """

    def __init__(
        self, seed, *, distance=1.2, offset=0.0, heading=0.0, face_yaw=0.4, face_rate=0.8, camera=True,
        motors=True, odom_until=inf, linear_scale=None,
    ):
        rng = self.rng = random.Random(seed)
        self.box = Target(2.0, 0.5, face_yaw, True)
        x, y = self.box.axis_point(distance)
        self.pose = Pose2D(x - offset * sin(face_yaw), y + offset * cos(face_yaw), wrap(face_yaw + heading))
        self.face_rate = face_rate
        self.camera = camera
        self.motors = motors
        self.odom_until = odom_until
        self.linear_scale = rng.uniform(0.85, 1.15) if linear_scale is None else linear_scale
        self.angular_scale = rng.uniform(0.8, 1.2)
        self.drift = rng.uniform(-0.04, 0.04)  # rad/s of unwanted turn while driving.
        self.step = 0
        self.smoothed = [0.0, 0.0]
        self.motor_queue = deque()
        self.actual = [0.0, 0.0]
        self.odom = deque()  # (available, stamp, pose)
        self.latest_odom = None
        self.detections = deque()  # (available, Detection)
        self.closest = inf
        self.commands = []

    @property
    def t(self):
        return self.step * DT

    def run(self, docking, steps, limit=150.0):
        command = steps.send(None)
        while self.t < limit:
            if self.step % CONTROL_STEPS == 0:
                while self.odom and self.odom[0][0] <= self.t:
                    self.latest_odom = self.odom.popleft()
                while self.detections and self.detections[0][0] <= self.t:
                    docking.add_detection(self.detections.popleft()[1])
                stamp, pose = (self.latest_odom[1:] if self.latest_odom else (0.0, None))
                try:
                    command = steps.send(Tick(self.t, pose, stamp))
                except StopIteration as done:
                    return done.value
                self.commands.append(command)
            self._physics(command)
        raise AssertionError('Docking did not finish.')

    def _physics(self, command):
        # Velocity smoother: accelerate at 0.4 m/s² and 0.6 rad/s², stop at 1.0, then apply the deadband.
        for axis, (accel, deadband) in enumerate(((0.4, 0.05), (0.6, 0.02))):
            current, target = self.smoothed[axis], command[axis]
            rate = 1.0 if abs(target) < abs(current) or target * current < 0 else accel
            self.smoothed[axis] = current + clamp(target - current, rate * DT)
        out = [s if abs(s) >= band else 0.0 for s, band in zip(self.smoothed, (0.05, 0.02))]
        self.motor_queue.append(out)
        linear, angular = self.motor_queue.popleft() if len(self.motor_queue) > 10 else (0.0, 0.0)

        if not self.motors:
            target = (0.0, 0.0)
        elif abs(linear) >= 0.02:
            target = (copysign(max(abs(linear), 0.10), linear) * self.linear_scale,
                      angular * self.angular_scale + self.drift)
        elif abs(angular) >= 0.02:
            target = (0.0, copysign(max(abs(angular), 0.15), angular) * self.angular_scale)
        else:
            target = (0.0, 0.0)
        for axis in range(2):
            self.actual[axis] += (target[axis] - self.actual[axis]) * min(1.0, DT / 0.08)
        self.pose = self.pose.moved(self.actual[0], self.actual[1], DT)
        self.closest = min(self.closest, self.box.axis(self.pose)[0])

        self.step += 1
        if self.step % ODOM_STEPS == 0 and self.t < self.odom_until:
            noisy = Pose2D(self.pose.x + self.rng.gauss(0, 0.002), self.pose.y + self.rng.gauss(0, 0.002),
                           self.pose.yaw + self.rng.gauss(0, 0.002))
            self.odom.append((self.t + ODOM_DELAY, self.t, noisy))
        if self.step % CAMERA_STEPS == 0 and self.camera:
            self._capture()

    def _capture(self):
        p = self.pose
        cx, cy = p.x + CAMERA_X * cos(p.yaw), p.y + CAMERA_X * sin(p.yaw)
        dx, dy = self.box.x - cx, self.box.y - cy
        depth = dx * cos(p.yaw) + dy * sin(p.yaw)
        lateral = -dx * sin(p.yaw) + dy * cos(p.yaw)
        if depth < 0.25 or abs(lateral) > depth * 0.55:  # D435 minimum depth and about ±29° of view.
            return
        depth += self.rng.gauss(0, 0.003 + 0.01 * depth * depth)
        lateral += self.rng.gauss(0, 0.003)
        x = cx + depth * cos(p.yaw) - lateral * sin(p.yaw)
        y = cy + depth * sin(p.yaw) + lateral * cos(p.yaw)
        yaw = self.box.yaw + self.rng.gauss(0, 0.035) if self.rng.random() < self.face_rate else None
        received = self.t + CAMERA_DELAY
        self.detections.append((received, Detection(received, x, y, yaw)))

    def final(self):
        distance, offset = self.box.axis(self.pose)
        return distance, offset, wrap(self.box.yaw - self.pose.yaw)


def dock(world, params=None, logs=None):
    log = logs.append if logs is not None else (lambda _: None)
    docking = Docking(params or DockingParams(), log=log, warn=log)
    return docking, world.run(docking, docking.dock())


def test_axis_coordinates():
    target = Target(1.0, 0.0, 0.0, True)
    assert target.axis(Pose2D(0.4, 0.1, 0.0)) == pytest.approx((0.6, 0.1))
    assert target.axis_point(0.6) == pytest.approx((0.4, 0.0))
    turned = Target(0.0, 1.0, 1.5707963, True)  # Face that is approached heading +y.
    assert turned.axis(Pose2D(-0.2, 0.3, 0.0)) == pytest.approx((0.7, 0.2), abs=1e-6)


@pytest.mark.parametrize('seed', range(40))
def test_docks_square_within_tolerance(seed):
    rng = random.Random(1000 + seed)
    world = World(
        seed, distance=rng.uniform(0.85, 1.6), offset=rng.uniform(-0.2, 0.2), heading=rng.uniform(-0.15, 0.15),
        face_yaw=rng.uniform(-3.0, 3.0),
    )
    params = DockingParams()
    docking, summary = dock(world, params)
    distance, offset, heading = world.final()
    assert summary.startswith('Docked')
    assert abs(distance - params.dock_distance) <= 0.04, distance
    assert abs(offset) <= 0.05, offset
    assert abs(degrees(heading)) <= 6.0, degrees(heading)
    assert world.closest >= params.dock_distance - 0.04, 'The chassis came closer than the docking distance.'


def test_docks_without_face_angle():
    world = World(3, distance=1.3, offset=0.05, face_rate=0.0)
    params = DockingParams()
    _, summary = dock(world, params)
    distance, _, _ = world.final()
    assert summary.startswith('Docked')
    assert abs(distance - params.dock_distance) <= 0.04


def test_fast_motors_are_corrected_back():
    world = World(5, distance=1.0, linear_scale=1.6)
    params = DockingParams()
    dock(world, params)
    distance, _, _ = world.final()
    assert abs(distance - params.dock_distance) <= params.final_tolerance + 0.01
    assert world.closest >= params.dock_distance - 0.06


def test_fails_when_the_box_is_not_seen():
    world = World(1, camera=False)
    with pytest.raises(DockingError) as error:
        dock(world)
    assert error.value.code == FAILED_TO_DETECT_DOCK
    assert all(command == STOP for command in world.commands)


def test_refuses_a_start_far_to_the_side():
    world = World(2, distance=1.6, offset=0.6, heading=-0.35)
    with pytest.raises(DockingError) as error:
        dock(world)
    assert error.value.code == FAILED_TO_DETECT_DOCK
    assert all(command == STOP for command in world.commands)


def test_stops_and_fails_on_stale_odometry():
    world = World(4, distance=1.4, odom_until=5.0)
    with pytest.raises(DockingError) as error:
        dock(world)
    assert error.value.code == FAILED_TO_CONTROL
    stale_ticks = int((DockingParams().max_pose_age + ODOM_DELAY + 0.2) / (CONTROL_STEPS * DT))
    assert all(command == STOP for command in world.commands[-stale_ticks:])


def test_fails_when_the_chassis_does_not_move():
    world = World(6, motors=False)
    with pytest.raises(DockingError) as error:
        dock(world)
    assert error.value.code == FAILED_TO_CONTROL


def test_undock_backs_out_along_the_axis():
    world = World(7, distance=1.4)
    params = DockingParams()
    docking, _ = dock(world, params)
    docked, _, _ = world.final()
    world.run(docking, docking.undock(docking.target, docking.start_distance))
    distance, offset, _ = world.final()
    assert distance == pytest.approx(docked + params.undock_distance, abs=0.05)
    assert abs(offset) <= 0.05


def test_undock_stops_at_the_docking_start():
    world = World(8, distance=0.8)
    docking, _ = dock(world)
    world.run(docking, docking.undock(docking.target, docking.start_distance))
    assert world.final()[0] == pytest.approx(0.8, abs=0.05)


def test_rejects_invalid_parameters():
    with pytest.raises(ValueError):
        DockingParams(final_speed=-0.1).validate()
    with pytest.raises(ValueError):
        DockingParams(checkpoints=(0.35,)).validate()
    with pytest.raises(ValueError):
        DockingParams(checkpoints=()).validate()
