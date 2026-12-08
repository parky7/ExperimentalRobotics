"""Staged docking to the face of the brown box.

The RealSense loses the box, or its depth, in the last 20-30 cm. So the robot measures the box while standing
still, drives part of the way on odometry, stops to measure again, and drives the last short leg blind. Every
leg follows a line straight out from the box face, so the robot arrives square to it.

This module has no ROS dependencies, so the sequence can be simulated and tested off the robot. box_docker.py
connects it to TF, the perception node and Nav2's velocity pipeline.

Docking.dock() and Docking.undock() are generators. Send them a Tick every control period, and they yield the
(linear, angular) velocity to command until the next one. They return a summary when finished and raise
DockingError on failure.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, fields
from math import atan2, copysign, cos, degrees, hypot, inf, sin
from statistics import median

DOCK_ACTION = '/box_docker/dock'
UNDOCK_ACTION = '/box_docker/undock'

# Error codes from nav2_msgs/action/DockRobot.
FAILED_TO_DETECT_DOCK = 904
FAILED_TO_CONTROL = 905

STOP = (0.0, 0.0)


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def clamp(value, limit):
    return max(-limit, min(limit, value))


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float

    def moved(self, linear, angular, seconds):
        """Pose after driving at these speeds for a short time."""
        heading = self.yaw + angular * seconds / 2.0
        return Pose2D(
            self.x + linear * seconds * cos(heading),
            self.y + linear * seconds * sin(heading),
            wrap(self.yaw + angular * seconds),
        )


@dataclass(frozen=True)
class Detection:
    """One camera measurement of the box face, in the odom frame."""

    received: float  # Seconds, on the clock in Tick.now.
    x: float
    y: float
    yaw: float | None  # Heading that points straight into the face, or None if the face angle was not measured.


@dataclass(frozen=True)
class Target:
    """Centre of the box face, and the heading that points straight into it, in the odom frame."""

    x: float
    y: float
    yaw: float
    face_measured: bool

    def axis(self, pose):
        """Distance from the robot to the face along the approach axis, and the robot's offset left of the axis."""
        c, s = cos(self.yaw), sin(self.yaw)
        dx, dy = pose.x - self.x, pose.y - self.y
        return -(c * dx + s * dy), c * dy - s * dx

    def axis_point(self, distance):
        """Point on the approach axis this far out from the face."""
        return self.x - distance * cos(self.yaw), self.y - distance * sin(self.yaw)


@dataclass(frozen=True)
class Tick:
    now: float  # Seconds.
    pose: Pose2D | None  # Latest odom → base_link, or None when it is unavailable.
    pose_stamp: float = 0.0  # When that pose was measured, in seconds on the same clock as now.


@dataclass
class DockingParams:
    # Where the robot stops: base_link ends front_offset + standoff from the box face.
    front_offset: float = 0.25  # base_link to the front of the chassis, in m.
    standoff: float = 0.08  # Gap left between the chassis and the box face, in m.
    # Distances from base_link to the face at which the robot stops and measures the box again. The last one must
    # still show the whole width of the box with valid depth. The leg after it is driven on odometry alone.
    checkpoints: tuple = (0.9, 0.6)
    approach_speed: float = 0.15  # m/s, to the checkpoints.
    final_speed: float = 0.12  # m/s, for the blind leg and corrections.
    lookahead: float = 0.35  # m. Shorter rejoins the approach axis faster but steers harder.
    max_drive_turn_rate: float = 0.30  # rad/s while driving.
    realign_angle: float = 0.35  # rad. Stop and turn in place when the axis is further off the heading than this.
    turn_speed: float = 0.32  # rad/s, fastest in-place turn.
    min_turn_speed: float = 0.20  # rad/s, slowest in-place turn that still turns the chassis.
    turn_gain: float = 1.5  # rad/s per rad of heading error, between the two speeds above.
    yaw_tolerance: float = 0.035  # rad. In-place turns stop inside this and accept twice this after settling.
    stop_lead: float = 0.02  # m. Stop this far before the goal to allow for coasting.
    final_tolerance: float = 0.03  # m. Allowed error in the final distance to the face.
    final_attempts: int = 3  # Tries at the final distance, counting the first.
    min_leg: float = 0.10  # m. Skip a checkpoint that is closer than this.
    settle_time: float = 0.6  # s to stand still before measuring, so odometry and the camera catch up.
    turn_settle_time: float = 0.4  # s to stand still after an in-place turn before checking it.
    sample_time: float = 0.6  # s of camera measurements to combine.
    min_samples: int = 5  # Camera measurements needed within sample_time.
    detect_timeout: float = 6.0  # s to wait for the box at the start.
    measure_timeout: float = 3.0  # s to wait for the box at a checkpoint before keeping the last estimate.
    max_range: float = 2.5  # m. Refuse to start further from the box than this.
    max_offset: float = 0.5  # m. Refuse to start further to the side of the approach axis than this.
    max_correction: float = 0.25  # m. Ignore a new box position this far from the last one.
    max_face_change: float = 0.30  # rad. Ignore a new face angle this far from the last one.
    max_face_angle: float = 0.80  # rad. Ignore a face angle this far from the line of sight.
    max_face_std: float = 0.10  # rad. Use the face angle only when perception's estimate is this good.
    max_pose_age: float = 0.5  # s. Stop when odometry is older than this.
    pose_timeout: float = 1.5  # s. Give up when odometry stays too old for this long.
    stall_time: float = 3.0  # s. Give up when the chassis does not move for this long while driving.
    undock_distance: float = 0.6  # m to back out along the approach axis after docking.
    undock_speed: float = 0.12  # m/s.

    @property
    def dock_distance(self):
        return self.front_offset + self.standoff

    def validate(self):
        for item in fields(self):
            value = getattr(self, item.name)
            values = value if isinstance(value, (tuple, list)) else (value,)
            if not values or not all(isinstance(v, (int, float)) and v == v and abs(v) != inf for v in values):
                raise ValueError(f'{item.name} must be a finite number.')
            if any(v <= 0 for v in values):
                raise ValueError(f'{item.name} must be positive.')
        if self.min_turn_speed > self.turn_speed:
            raise ValueError('min_turn_speed must not exceed turn_speed.')
        if min(self.checkpoints) < self.dock_distance + self.min_leg:
            raise ValueError(
                f'Every checkpoint must be at least min_leg ({self.min_leg} m) beyond the docking distance '
                f'({self.dock_distance:.2f} m).'
            )


class DockingError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


class Docking:
    def __init__(self, params, log=print, warn=print):
        params.validate()
        self.p = params
        self._log = log
        self._warn = warn
        self.phase = 'starting'
        self.measuring = True  # For action feedback.
        self.target = None  # Latest box estimate, in odom.
        self.start_distance = None  # Distance to the face when docking began.
        self.pose = None  # Latest robot pose, advanced to the current time by the commands sent since.
        self._now = -inf
        self._detections = []
        self._sent = deque()  # (time, linear, angular) of each command, for extrapolating the pose.
        self._stall = None

    def add_detection(self, detection):
        self._detections.append(detection)
        del self._detections[:-300]

    # Sequences

    def dock(self):
        p = self.p
        yield from self._step()
        target = yield from self._measure(None, p.detect_timeout)
        distance, offset = target.axis(self.pose)
        self.start_distance = distance
        if distance > p.max_range:
            raise DockingError(
                FAILED_TO_DETECT_DOCK, f'The box is {distance:.2f} m away. Start within {p.max_range:.1f} m of it.')
        if abs(offset) > p.max_offset:
            raise DockingError(
                FAILED_TO_DETECT_DOCK,
                f'The robot is {abs(offset):.2f} m to the side of the box. Start within {p.max_offset:.2f} m of '
                'the line straight out from its face.',
            )

        for checkpoint in sorted(p.checkpoints, reverse=True):
            if distance - checkpoint < p.min_leg:
                continue
            self._log(f'Driving to {checkpoint:.2f} m from the box face.')
            yield from self._drive(target, checkpoint, p.approach_speed, align=True)
            target = yield from self._measure(target, p.measure_timeout)
            distance, offset = target.axis(self.pose)

        goal = p.dock_distance
        self._log(f'Driving the last {distance - goal:.2f} m on odometry.')
        for attempt in range(1, p.final_attempts + 1):
            align = attempt == 1 and distance - goal >= p.min_leg
            yield from self._drive(target, goal, p.final_speed, align=align)
            self.phase = 'checking the final distance'
            yield from self._hold(p.settle_time)
            distance, offset = target.axis(self.pose)
            error = distance - goal
            if abs(error) <= p.final_tolerance:
                heading = degrees(wrap(target.yaw - self.pose.yaw))
                summary = (
                    f'Docked {distance:.3f} m from the box face (goal {goal:.3f} m), '
                    f'{abs(offset):.3f} m {"left" if offset > 0 else "right"} of its centre line, '
                    f'turned {abs(heading):.1f}° {"right" if heading > 0 else "left"} of square.'
                )
                self._log(summary)
                return summary
            self._warn(f'Stopped {abs(error):.3f} m {"short of" if error > 0 else "past"} the goal. Correcting.')
        raise DockingError(
            FAILED_TO_CONTROL,
            f'Stopped {distance:.3f} m from the box face after {p.final_attempts} tries. The goal is {goal:.3f} m.',
        )

    def undock(self, target, start_distance):
        """Back straight out along the approach axis, no further than where docking began."""
        p = self.p
        self.measuring = False
        yield from self._step()
        distance, _ = target.axis(self.pose)
        goal = min(distance + p.undock_distance, max(start_distance, distance))
        if goal - distance <= p.stop_lead:
            return 'Already clear of the box.'
        self.phase = 'backing away from the box'
        heading = self.pose.yaw  # Hold the docked heading so the chassis does not swing near the box.
        while target.axis(self.pose)[0] < goal - p.stop_lead:
            yield from self._step(-p.undock_speed, self._hold_heading(heading))
        yield from self._step()
        return f'Backed out to {target.axis(self.pose)[0]:.2f} m from the box face.'

    # Motions

    def _drive(self, target, distance, speed, *, align):
        """Drive along the approach axis until base_link is `distance` from the face, then stop."""
        p = self.p
        self.measuring = False
        if target.axis(self.pose)[0] < distance:
            self.phase = 'backing up to the approach distance'
            while target.axis(self.pose)[0] < distance - p.stop_lead:
                yield from self._step(-speed, self._hold_heading(target.yaw))
            yield from self._step()
            return

        if align:
            heading = self._axis_heading(target)
            if abs(wrap(heading - self.pose.yaw)) > 2.0 * p.yaw_tolerance:
                yield from self._turn_to(heading)
        self.phase = 'approaching the box'
        while target.axis(self.pose)[0] - distance > p.stop_lead:
            heading = self._axis_heading(target)
            error = wrap(heading - self.pose.yaw)
            if abs(error) > p.realign_angle:
                yield from self._step()
                yield from self._turn_to(heading)
                self.phase = 'approaching the box'
                continue
            # Pure pursuit to a point on the axis one lookahead ahead of the robot.
            curvature = 2.0 * sin(error) / p.lookahead
            yield from self._step(speed, clamp(speed * curvature, p.max_drive_turn_rate))
        yield from self._step()

    def _turn_to(self, heading):
        p = self.p
        self.phase = 'turning toward the box'
        for _ in range(3):
            limit = self._now + abs(wrap(heading - self.pose.yaw)) / p.min_turn_speed * 2.0 + 3.0
            while self._now < limit:
                error = wrap(heading - self.pose.yaw)
                if abs(error) <= p.yaw_tolerance:
                    break
                rate = min(p.turn_speed, max(p.min_turn_speed, p.turn_gain * abs(error)))
                yield from self._step(0.0, copysign(rate, error))
            yield from self._hold(p.turn_settle_time)
            if abs(wrap(heading - self.pose.yaw)) <= 2.0 * p.yaw_tolerance:
                return
        self._warn(f'Heading still {degrees(abs(wrap(heading - self.pose.yaw))):.1f}° off after turning.')

    def _hold(self, seconds):
        end = self._now + seconds
        while self._now < end:
            yield from self._step()

    def _measure(self, previous, timeout):
        """Stand still, then estimate the box from camera measurements taken after the robot settled."""
        p = self.p
        self.phase, self.measuring = 'measuring the box', True
        yield from self._hold(p.settle_time)
        start = self._now
        self._detections = [d for d in self._detections if d.received >= start]
        while True:
            samples = [d for d in self._detections if d.received >= start]
            if len(samples) >= p.min_samples and self._now - start >= p.sample_time:
                break
            if self._now - start >= timeout:
                if previous is None:
                    raise DockingError(
                        FAILED_TO_DETECT_DOCK,
                        f'Saw the box {len(samples)} times in {timeout:.0f} s. Point the camera at the box and '
                        'check that the perception node publishes /object_pose.',
                    )
                self._warn(f'Saw the box only {len(samples)} times. Keeping the previous estimate.')
                return previous
            yield from self._step()
        target = self._estimate(samples, previous)
        self.target = target
        return target

    # Helpers

    def _estimate(self, samples, previous):
        p = self.p
        x = median(d.x for d in samples)
        y = median(d.y for d in samples)
        bearing = atan2(y - self.pose.y, x - self.pose.x)
        faces = [d.yaw for d in samples if d.yaw is not None]
        yaw = None
        if 2 * len(faces) >= len(samples):
            yaw = wrap(bearing + median(wrap(face - bearing) for face in faces))
            if abs(wrap(yaw - bearing)) > p.max_face_angle:
                self._warn(f'Face angle {degrees(wrap(yaw - bearing)):.0f}° from the line of sight. Ignoring it.')
                yaw = None
            elif previous is not None and previous.face_measured and abs(wrap(yaw - previous.yaw)) > p.max_face_change:
                self._warn(
                    f'Face angle changed by {degrees(abs(wrap(yaw - previous.yaw))):.0f}°. Keeping the last one.')
                yaw = None
        if yaw is not None:
            target = Target(x, y, yaw, True)
        elif previous is not None:
            target = Target(x, y, previous.yaw, previous.face_measured)
        else:
            target = Target(x, y, bearing, False)  # Approach straight in along the line of sight.

        distance, offset = target.axis(self.pose)
        if previous is not None:
            shift = hypot(x - previous.x, y - previous.y)
            if shift > p.max_correction:
                self._warn(f'The box appears to have moved {shift:.2f} m. Keeping the last estimate.')
                return previous
            self._log(f'Box re-measured {distance:.2f} m ahead. The estimate moved {shift * 100:.1f} cm.')
        else:
            face = 'measured' if target.face_measured else 'not measured, so approaching along the line of sight'
            self._log(
                f'Box found {distance:.2f} m ahead. The robot is {abs(offset):.2f} m '
                f'{"left" if offset > 0 else "right"} of its centre line. Face angle {face}.'
            )
        return target

    def _axis_heading(self, target):
        """Heading to the point on the approach axis one lookahead ahead of the robot."""
        distance, _ = target.axis(self.pose)
        x, y = target.axis_point(distance - self.p.lookahead)
        return atan2(y - self.pose.y, x - self.pose.x)

    def _hold_heading(self, heading):
        return clamp(wrap(heading - self.pose.yaw), self.p.max_drive_turn_rate)

    def _step(self, linear=0.0, angular=0.0):
        """Command one velocity for one tick. Returns once a fresh pose arrives, stopping the robot until then."""
        command = (linear, angular)
        stale_since = None
        while True:
            self._sent.append((self._now, *command))
            tick = yield command
            self._now = tick.now
            age = tick.now - tick.pose_stamp
            if tick.pose is not None and -0.1 <= age <= self.p.max_pose_age:
                break
            if stale_since is None:
                stale_since = tick.now
                self._warn('Odometry is stale. Stopping until it updates.')
            elif tick.now - stale_since > self.p.pose_timeout:
                raise DockingError(FAILED_TO_CONTROL, f'Odometry was stale for {self.p.pose_timeout:.1f} s.')
            command = STOP

        while len(self._sent) > 1 and self._sent[1][0] < tick.now - 2.0:
            self._sent.popleft()
        self._check_stall(tick, moving=command != STOP and stale_since is None)
        self.pose = self._extrapolate(tick.pose, tick.pose_stamp, tick.now)
        return self.pose

    def _extrapolate(self, pose, stamp, now):
        """Advance a measured pose by the commands sent since it was measured."""
        sent = list(self._sent)
        for index, (start, linear, angular) in enumerate(sent):
            end = sent[index + 1][0] if index + 1 < len(sent) else now
            begin, finish = max(start, stamp), min(end, now)
            if finish > begin:
                pose = pose.moved(linear, angular, finish - begin)
        return pose

    def _check_stall(self, tick, *, moving):
        if not moving:
            self._stall = None
            return
        if self._stall is not None:
            since, pose = self._stall
            if hypot(tick.pose.x - pose.x, tick.pose.y - pose.y) < 0.02 and abs(wrap(tick.pose.yaw - pose.yaw)) < 0.04:
                if tick.now - since > self.p.stall_time:
                    raise DockingError(
                        FAILED_TO_CONTROL,
                        f'The chassis did not move for {self.p.stall_time:.0f} s while driving. Check for an '
                        'obstruction, the collision monitor, and drive power.',
                    )
                return
        self._stall = (tick.now, tick.pose)
