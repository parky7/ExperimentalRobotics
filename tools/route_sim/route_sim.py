#!/usr/bin/env python3
"""Closed-loop simulation of the FridgeBot drive stack, for checks without the robot. Simulation only.

It reimplements the parts of Nav2 Jazzy this stack uses (straight-line plans, the rotation shim, regulated pure
pursuit, the velocity smoother, the collision monitor's approach action, goal and progress checkers) from
nav2_params.yaml, and drives the real motor loop in src/motor_interface through motor_bridge.cpp. The
coordinator's localization gate and settle check come from waypoint_navigation.route_guard.

The chassis is a per-side DC motor model with friction. Its constants are assumptions, not measurements: see
CHASSIS below and "Measurements still needed" in src/waypoint_navigation/README.md.

    python3 tools/route_sim/route_sim.py                      # current code and nav2_params.yaml
    python3 tools/route_sim/route_sim.py --old-motor-src DIR --params OLD.yaml   # an earlier commit
"""
from __future__ import annotations

import argparse
import ctypes
from dataclasses import dataclass, field, replace
import math
import os
import pathlib
import random
import statistics
import subprocess
import sys

import yaml

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(REPO / 'src' / 'waypoint_navigation'))
from waypoint_navigation.route_guard import LocalizationGate, Pose, SettleDetector  # noqa: E402

DT = 0.005  # s, physics and IMU step
ICP_PERIOD = 0.1
ICP_DELAY = 0.12  # s from scan to pose available
MOTOR_PERIOD = 0.05
WATCH_PERIOD = 0.2  # waypoint coordinator TF check
FOOTPRINT_RADIUS = 0.22


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# ---------------------------------------------------------------------------------------------------------------
# Motor loop bridge

class Calibration(ctypes.Structure):
    _fields_ = [(name, ctypes.c_double) for name in (
        'left_breakaway', 'right_breakaway', 'left_counts_per_mps', 'right_counts_per_mps', 'breakaway_speed',
        'breakaway_turn_rate', 'turn_gain', 'left_turn_scale', 'right_turn_scale', 'max_drive_trim',
        'max_turn_trim')] + [('yaw_feedback', ctypes.c_int)] + [
        (name, ctypes.c_double) for name in (
            'turn_handoff', 'settled_yaw_rate', 'left_turn_breakaway', 'right_turn_breakaway')]


def load_bridge(motor_src, build_dir, old):
    build_dir.mkdir(parents=True, exist_ok=True)
    library = build_dir / ('motor_bridge_old.so' if old else 'motor_bridge.so')
    command = [os.environ.get('CXX', 'c++'), '-std=c++17', '-O2', '-shared', '-fPIC', f'-I{motor_src}',
               str(HERE / 'motor_bridge.cpp'), '-o', str(library)]
    if old:
        command.insert(1, '-DOLD_MOTOR')
    subprocess.run(command, check=True)
    lib = ctypes.CDLL(str(library))
    lib.loop_create.restype = ctypes.c_void_p
    lib.loop_create.argtypes = [ctypes.POINTER(Calibration)]
    lib.loop_destroy.argtypes = [ctypes.c_void_p]
    for name in ('loop_command',):
        getattr(lib, name).argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double]
    lib.loop_imu.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_double]
    lib.loop_tick.argtypes = [ctypes.c_void_p, ctypes.c_double]
    lib.loop_counts.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int)]
    lib.loop_trim.restype = ctypes.c_double
    lib.loop_trim.argtypes = [ctypes.c_void_p]
    return lib


class MotorLoop:
    def __init__(self, lib, motor):
        self.lib = lib
        self.handle = lib.loop_create(ctypes.byref(Calibration(
            motor['left_breakaway'], motor['right_breakaway'], motor['left_counts_per_mps'],
            motor['right_counts_per_mps'], motor['breakaway_speed'], motor['breakaway_turn_rate'],
            motor['turn_gain'], motor['left_turn_scale'], motor['right_turn_scale'], motor['max_drive_trim'],
            motor['max_turn_trim'], int(motor['yaw_feedback']), motor['turn_handoff'], motor['settled_yaw_rate'],
            motor['left_turn_breakaway'], motor['right_turn_breakaway'])))
        self._left = ctypes.c_int()
        self._right = ctypes.c_int()

    def __del__(self):
        self.lib.loop_destroy(self.handle)

    def command(self, v, w, now):
        self.lib.loop_command(self.handle, v, w, now)

    def imu(self, rate, now):
        self.lib.loop_imu(self.handle, rate, now)

    def tick(self, now):
        self.lib.loop_tick(self.handle, now)

    def counts(self):
        self.lib.loop_counts(self.handle, ctypes.byref(self._left), ctypes.byref(self._right))
        return self._left.value, self._right.value


# ---------------------------------------------------------------------------------------------------------------
# Configuration from nav2_params.yaml

@dataclass
class Config:
    controller_frequency: float
    failure_tolerance: float
    progress_radius: float
    progress_angle: float
    progress_allowance: float
    xy_tolerance: float
    goal_reached_tol: float
    # Rotation shim
    shim_threshold: float
    shim_disengage: float
    shim_sampling: float
    rotate_vel: float
    max_angular_accel: float
    max_pose_age: float
    route_pose_age: float  # waypoint_return max_pose_age: older stops the route for an operator
    # Regulated pure pursuit
    desired: float
    lookahead: float
    min_approach: float
    approach_dist: float
    use_regulated: bool
    min_radius: float
    regulated_min: float
    use_rotate_to_heading: bool
    rotate_min_angle: float
    # Velocity smoother
    max_velocity: tuple
    min_velocity: tuple
    max_accel: tuple
    max_decel: tuple
    deadband: tuple
    smoothing_frequency: float
    velocity_timeout: float
    # Collision monitor
    time_before_collision: float
    simulation_time_step: float
    min_points: int
    motor: dict = field(default_factory=dict)


def load_config(path, overrides=None):
    data = yaml.safe_load(pathlib.Path(path).read_text())
    cs = data['controller_server']['ros__parameters']
    fp = cs['FollowPath']
    vs = data['velocity_smoother']['ros__parameters']
    cm = data['collision_monitor']['ros__parameters']
    approach = cm[cm['polygons'][0]]
    mi = data['motor_interface']['ros__parameters']
    motor = {
        'left_breakaway': float(mi['left_breakaway']), 'right_breakaway': float(mi['right_breakaway']),
        # The older mixer had these in code: 90 and 70 counts per m/s, times 0.7.
        'left_counts_per_mps': float(mi.get('left_counts_per_mps', 63.0)),
        'right_counts_per_mps': float(mi.get('right_counts_per_mps', 49.0)),
        'breakaway_speed': float(mi.get('breakaway_speed', 0.04)),
        'breakaway_turn_rate': float(mi.get('breakaway_turn_rate', 0.12)),
        'turn_gain': float(mi.get('turn_gain', 150.0)),
        'left_turn_scale': float(mi.get('left_turn_scale', 1.0)),
        'right_turn_scale': float(mi.get('right_turn_scale', 1.0)),
        'max_drive_trim': float(mi.get('max_drive_trim', 120.0)),
        'max_turn_trim': float(mi.get('max_turn_trim', 120.0)),
        'yaw_feedback': bool(mi.get('yaw_feedback', True)),
        'turn_handoff': float(mi.get('turn_handoff', 0.0)),  # absent before this change
        'settled_yaw_rate': float(mi.get('settled_yaw_rate', 0.05)),
        # Absent before turning in place had its own breakaway; it used the driving breakaway then.
        'left_turn_breakaway': float(mi.get('left_turn_breakaway', mi['left_breakaway'])),
        'right_turn_breakaway': float(mi.get('right_turn_breakaway', mi['right_breakaway'])),
    }
    config = Config(
        controller_frequency=float(cs['controller_frequency']),
        failure_tolerance=float(cs['failure_tolerance']),
        progress_radius=float(cs['progress_checker']['required_movement_radius']),
        progress_angle=float(cs['progress_checker'].get('required_movement_angle', 10.0)),
        progress_allowance=float(cs['progress_checker']['movement_time_allowance']),
        xy_tolerance=float(cs['waypoint_position_checker']['xy_goal_tolerance']),
        goal_reached_tol=float(data['bt_navigator']['ros__parameters']['goal_reached_tol']),
        shim_threshold=float(fp['angular_dist_threshold']),
        shim_disengage=float(fp['angular_disengage_threshold']),
        shim_sampling=float(fp['forward_sampling_distance']),
        rotate_vel=float(fp['rotate_to_heading_angular_vel']),
        max_angular_accel=float(fp.get('max_angular_accel', 3.2)),
        max_pose_age=float(fp.get('max_alignment_pose_age', 0.5)),
        route_pose_age=float(data.get('waypoint_return', {}).get('ros__parameters', {}).get('max_pose_age', 1.0)),
        desired=float(fp['desired_linear_vel']),
        lookahead=float(fp['lookahead_dist']),
        min_approach=float(fp['min_approach_linear_velocity']),
        approach_dist=float(fp['approach_velocity_scaling_dist']),
        use_regulated=bool(fp['use_regulated_linear_velocity_scaling']),
        min_radius=float(fp['regulated_linear_scaling_min_radius']),
        regulated_min=float(fp['regulated_linear_scaling_min_speed']),
        use_rotate_to_heading=bool(fp['use_rotate_to_heading']),
        rotate_min_angle=float(fp['rotate_to_heading_min_angle']),
        max_velocity=tuple(map(float, vs['max_velocity'])),
        min_velocity=tuple(map(float, vs['min_velocity'])),
        max_accel=tuple(map(float, vs['max_accel'])),
        max_decel=tuple(map(float, vs['max_decel'])),
        deadband=tuple(map(float, vs.get('deadband_velocity', [0.0, 0.0, 0.0]))),
        smoothing_frequency=float(vs['smoothing_frequency']),
        velocity_timeout=float(vs['velocity_timeout']),
        time_before_collision=float(approach['time_before_collision']),
        simulation_time_step=float(approach['simulation_time_step']),
        min_points=int(approach['min_points']),
        motor=motor,
    )
    return replace(config, **(overrides or {}))


# ---------------------------------------------------------------------------------------------------------------
# Chassis

@dataclass
class Chassis:
    """True chassis, relative to the calibration in nav2_params.yaml. Assumed, not measured."""
    breakaway_scale: tuple = (1.0, 1.0)  # true static breakaway / calibrated, left and right
    slope_scale: tuple = (1.0, 1.0)      # true counts per m/s / calibrated
    kinetic: float = 1.0                 # rolling friction / static breakaway
    tau: float = 1.0                     # s, motor and drivetrain time constant
    traction: float = 2.5                # m/s², per side
    pivot_scrub: float = 1.15            # extra friction while the sides turn in opposite directions
    drift: float = 0.0                   # rad/s of unwanted turn at 0.08 m/s
    turn_scale: float = 1.0              # true counts per rad/s / calibrated turn_gain


CHASSIS = Chassis()
# tools/drive_steps.py on the lab floor, 2026-12-08: starts from rest at about 38 counts, rolls at about
# 18 + 170 x speed, against the calibrated 30 + 110 x speed. Turning in place was not measured.
MEASURED = Chassis(breakaway_scale=(38.0 / 30.0, 38.0 / 30.0), slope_scale=(170.0 / 110.0, 170.0 / 110.0),
                   kinetic=18.0 / 38.0)


class Plant:
    def __init__(self, chassis, motor, pose):
        self.c = chassis
        self.b = [motor['left_breakaway'] * chassis.breakaway_scale[0],
                  motor['right_breakaway'] * chassis.breakaway_scale[1]]
        self.k = [motor['left_counts_per_mps'] * chassis.slope_scale[0],
                  motor['right_counts_per_mps'] * chassis.slope_scale[1]]
        # Turning in place is calibrated separately and was not measured: assume it matches.
        self.bt = [motor['left_turn_breakaway'], motor['right_turn_breakaway']]
        self.turn_gain = motor['turn_gain'] * chassis.turn_scale
        self.s = [0.0, 0.0]
        self.x, self.y, self.yaw = pose
        self.v = 0.0
        self.w = 0.0

    def step(self, counts, dt):
        pivot = counts[0] * counts[1] < 0
        for side in (0, 1):
            c, s, k = counts[side], self.s[side], self.k[side]
            b = self.bt[side] * self.c.pivot_scrub if pivot else self.b[side]
            rolling = b * self.c.kinetic
            if s == 0.0:
                if abs(c) <= b:
                    continue
                force = math.copysign((abs(c) - rolling) / k, c)
            else:
                force = c / k - math.copysign(rolling / k, s)
            accel = max(-self.c.traction, min(self.c.traction, (force - s) / self.c.tau))
            new = s + accel * dt
            if s != 0.0 and (new == 0.0 or (new > 0.0) != (s > 0.0)) and abs(c) <= b:
                new = 0.0
            self.s[side] = new
        k_mean = (self.k[0] + self.k[1]) / 2.0
        self.v = (self.s[0] + self.s[1]) / 2.0
        self.w = (self.s[1] - self.s[0]) / 2.0 * k_mean / self.turn_gain + self.c.drift * self.v / 0.08
        heading = self.yaw + self.w * dt / 2.0
        self.x += self.v * math.cos(heading) * dt
        self.y += self.v * math.sin(heading) * dt
        self.yaw = wrap(self.yaw + self.w * dt)


# ---------------------------------------------------------------------------------------------------------------
# Nav2 pieces

class Smoother:
    """nav2_velocity_smoother, OPEN_LOOP, axes x and theta."""

    def __init__(self, config):
        self.cfg = config
        self.last = [0.0, 0.0]
        self.target = None
        self.target_time = -1e9
        self.stopped = True

    def input(self, v, w, now):
        self.target = (v, w)
        self.target_time = now
        self.stopped = False

    def update(self, now):
        """Returns the smoothed command to publish, or None when it publishes nothing."""
        if self.target is None or self.stopped:
            return None
        target = self.target
        if now - self.target_time > self.cfg.velocity_timeout:
            if self.last == [0.0, 0.0]:
                self.stopped = True
                return None
            target = (0.0, 0.0)
        out = []
        for axis, index in ((0, 0), (1, 2)):
            cmd = min(self.cfg.max_velocity[index], max(self.cfg.min_velocity[index], target[axis]))
            current = self.last[axis]
            if abs(cmd) >= abs(current) and current * cmd >= 0.0:
                high, low = self.cfg.max_accel[index], -self.cfg.max_accel[index]
            else:
                high, low = -self.cfg.max_decel[index], self.cfg.max_decel[index]
            f = self.cfg.smoothing_frequency
            out.append(current + min(high / f, max(low / f, cmd - current)))
        self.last = out
        return tuple(0.0 if abs(value) < self.cfg.deadband[index] else value
                     for value, index in zip(out, (0, 2)))


class CollisionMonitor:
    """Approach action on a circular footprint, fed by a simulated LaserScan."""

    def __init__(self, config, obstacles, min_range):
        self.cfg = config
        self.obstacles = obstacles  # circles (x, y, r) in the world
        self.min_range = min_range
        self.points = []
        self.state = 'clear'

    def scan(self, plant):
        """Ray-cast every 0.2° from base_link. Returns points in base_link."""
        points = []
        for ox, oy, radius in self.obstacles:
            dx, dy = ox - plant.x, oy - plant.y
            distance = math.hypot(dx, dy)
            if distance <= radius:
                continue
            bearing = math.atan2(dy, dx) - plant.yaw
            half = math.asin(min(1.0, radius / distance))
            step = math.radians(0.2)
            a = bearing - half
            while a <= bearing + half:
                # Ray from the origin at angle a against the circle centred at (lx, ly).
                lx = distance * math.cos(bearing)
                ly = distance * math.sin(bearing)
                ux, uy = math.cos(a), math.sin(a)
                along = lx * ux + ly * uy
                miss2 = lx * lx + ly * ly - along * along
                if miss2 <= radius * radius:
                    hit = along - math.sqrt(radius * radius - miss2)
                    if self.min_range <= hit <= 20.0:
                        points.append((hit * ux, hit * uy))
                a += step
        self.points = points

    def collision_time(self, v, w):
        if len(self.points) < self.cfg.min_points:
            return -1.0
        t = 0.0
        while t <= self.cfg.time_before_collision + 1e-9:
            # Robot pose after t at constant (v, w), from base_link.
            if abs(w) < 1e-6:
                px, py, pyaw = v * t, 0.0, 0.0
            else:
                pyaw = w * t
                px, py = v / w * math.sin(pyaw), v / w * (1.0 - math.cos(pyaw))
            c, s = math.cos(-pyaw), math.sin(-pyaw)
            inside = 0
            for x, y in self.points:
                rx, ry = x - px, y - py
                if (c * rx - s * ry) ** 2 + (s * rx + c * ry) ** 2 <= FOOTPRINT_RADIUS ** 2:
                    inside += 1
            if inside >= self.cfg.min_points:
                return t
            t += self.cfg.simulation_time_step
        return -1.0

    def filter(self, v, w):
        t = self.collision_time(v, w)
        if t < 0.0:
            self.state = 'clear'
            return v, w
        ratio = t / self.cfg.time_before_collision
        self.state = 'stop' if ratio == 0.0 else 'approach'
        return v * ratio, w * ratio


@dataclass
class Leg:
    goal: tuple
    start_pose: tuple
    start_time: float
    result: str = ''
    success_time: float = math.nan
    settle_time: float = math.nan
    end_pose: tuple = None
    samples: list = field(default_factory=list)  # (t, v_true, a_true, v_smoothed, monitor state, turning)


class Navigator:
    """One NavigateToPose goal with navigate_waypoint.xml: plan at 1 Hz, FollowPath, then GoalReached."""

    def __init__(self, cfg, goal, now):
        self.cfg = cfg
        self.goal = goal  # (x, y)
        self.path = None
        self.path_updated = True  # rotate_to_heading_once: the shim aligns once per goal.
        self.in_rotation = False
        self.last_angular = 0.0
        self.last_plan = -1e9
        self.progress_pose = None
        self.progress_time = now
        self.last_valid = now
        self.done = None  # 'succeeded', 'failed: ...'

    def plan(self, pose, now):
        if now - self.last_plan < 1.0 - 1e-9:
            return
        self.last_plan = now
        x0, y0 = pose[0], pose[1]
        gx, gy = self.goal
        length = math.hypot(gx - x0, gy - y0)
        count = max(2, int(length / 0.05) + 1)
        self.path = [(x0 + (gx - x0) * i / (count - 1), y0 + (gy - y0) * i / (count - 1)) for i in range(count)]

    def _local(self, pose, point):
        dx, dy = point[0] - pose[0], point[1] - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return c * dx + s * dy, -s * dx + c * dy

    def control(self, pose, stamp, measured_w, now):
        """Returns (v, w) to publish, or None after the goal ends (zero is published by the caller)."""
        cfg = self.cfg
        dt = 1.0 / cfg.controller_frequency
        # Progress checker.
        if self.progress_pose is None or math.hypot(pose[0] - self.progress_pose[0], pose[1] - self.progress_pose[1]) > \
                cfg.progress_radius or abs(wrap(pose[2] - self.progress_pose[2])) > cfg.progress_angle:
            self.progress_pose = pose
            self.progress_time = now
        elif now - self.progress_time > cfg.progress_allowance:
            self.done = 'failed: no progress'
            return None
        # PoseTimedRotationShim: stale pose stops the robot, then the server gives up after failure_tolerance.
        if now - stamp > cfg.max_pose_age:
            self.last_angular = 0.0
            if now - self.last_valid > cfg.failure_tolerance:
                self.done = 'failed: stale pose'
                return None
            return 0.0, 0.0
        self.last_valid = now
        command = self._shim(pose, dt)
        if command is None:
            command = self._pure_pursuit(pose, measured_w, dt)
        self.last_angular = command[1]
        # Goal checker after computing the command.
        if math.hypot(self.goal[0] - pose[0], self.goal[1] - pose[1]) <= cfg.xy_tolerance:
            self.done = 'succeeded' if math.hypot(self.goal[0] - pose[0], self.goal[1] - pose[1]) <= \
                cfg.goal_reached_tol else 'failed: GoalReached'
            return None
        return command

    def _shim(self, pose, dt):
        cfg = self.cfg
        if not self.path_updated:
            return None
        start = self.path[0]
        sample = next((p for p in self.path[1:] if math.hypot(p[0] - start[0], p[1] - start[1]) >=
                       cfg.shim_sampling), self.path[-1])
        lx, ly = self._local(pose, sample)
        heading = math.atan2(ly, lx)
        threshold = cfg.shim_disengage if self.in_rotation else cfg.shim_threshold
        if abs(heading) > threshold:
            self.in_rotation = True
            w = math.copysign(cfg.rotate_vel, heading)
            w = max(self.last_angular - cfg.max_angular_accel * dt, min(self.last_angular + cfg.max_angular_accel * dt, w))
            stop = math.sqrt(2.0 * cfg.max_angular_accel * abs(heading))
            if abs(w) > stop:
                w = math.copysign(stop, w)
            return 0.0, w
        self.in_rotation = False
        self.path_updated = False
        return None

    def _pure_pursuit(self, pose, measured_w, dt):
        cfg = self.cfg
        local = [self._local(pose, p) for p in self.path]
        # Prune to the closest point and beyond.
        closest = min(range(len(local)), key=lambda i: local[i][0] ** 2 + local[i][1] ** 2)
        local = local[closest:]
        carrot = local[-1]
        for i in range(1, len(local)):
            if math.hypot(*local[i]) >= cfg.lookahead:
                ax, ay = local[i - 1]
                bx, by = local[i]
                # Interpolate along the segment to the lookahead circle.
                lo, hi = 0.0, 1.0
                for _ in range(30):
                    mid = (lo + hi) / 2.0
                    if math.hypot(ax + (bx - ax) * mid, ay + (by - ay) * mid) < cfg.lookahead:
                        lo = mid
                    else:
                        hi = mid
                carrot = (ax + (bx - ax) * hi, ay + (by - ay) * hi)
                break
        remaining = sum(math.hypot(local[i + 1][0] - local[i][0], local[i + 1][1] - local[i][1])
                        for i in range(len(local) - 1)) + math.hypot(*local[0])

        def rotate(angle):
            w = math.copysign(cfg.rotate_vel, angle)
            w = max(measured_w - cfg.max_angular_accel * dt, min(measured_w + cfg.max_angular_accel * dt, w))
            stop = math.sqrt(2.0 * cfg.max_angular_accel * abs(angle))
            return 0.0, (math.copysign(stop, w) if abs(w) > stop else w)

        angle = math.atan2(carrot[1], carrot[0])
        if cfg.use_rotate_to_heading and math.hypot(*carrot) < cfg.xy_tolerance:
            return rotate(wrap(math.atan2(self.goal[1] - self.path[0][1], self.goal[0] - self.path[0][0]) - pose[2]))
        if cfg.use_rotate_to_heading and abs(angle) > cfg.rotate_min_angle:
            return rotate(angle)
        d2 = carrot[0] ** 2 + carrot[1] ** 2
        curvature = 2.0 * carrot[1] / d2 if d2 > 0.001 else 0.0
        v = cfg.desired
        if cfg.use_regulated and curvature != 0.0:
            radius = abs(1.0 / curvature)
            if radius < cfg.min_radius:
                v *= 1.0 - abs(radius - cfg.min_radius) / cfg.min_radius
        v = max(v, cfg.regulated_min)
        scale = math.hypot(*local[-1]) / cfg.approach_dist if remaining < cfg.approach_dist else 1.0
        v = min(v, max(v * scale, cfg.min_approach))
        v = min(abs(v), cfg.desired)
        return v, v * curvature


# ---------------------------------------------------------------------------------------------------------------
# Scenario runner

@dataclass
class Scenario:
    name: str
    route: list                  # waypoint positions, last one is the turnaround
    obstacles: list = field(default_factory=list)
    lidar_min_range: float = 0.2
    icp_dropout: tuple = None    # (start, end) seconds without ICP poses
    confirm_at: float = None     # when an operator calls resume
    return_home: bool = False
    time_limit: float = 240.0


class Run:
    def __init__(self, scenario, cfg, lib, chassis, seed):
        self.sc = scenario
        self.cfg = cfg
        self.rng = random.Random(seed)
        self.plant = Plant(chassis, cfg.motor, (0.0, 0.0, 0.0))
        self.motor = MotorLoop(lib, cfg.motor)
        self.smoother = Smoother(cfg)
        self.monitor = CollisionMonitor(cfg, scenario.obstacles, scenario.lidar_min_range)
        self.gate = LocalizationGate()
        self.settle = SettleDetector()
        self.icp = []         # (available, stamp, pose)
        self.pose = None      # latest available ICP pose
        self.pose_stamp = -1e9
        self.prev_pose = None
        self.counts = (0, 0)
        self.serial = []      # (apply_time, counts)
        self.nav = None
        self.legs = []
        self.queue = [tuple(p) for p in scenario.route]
        if scenario.return_home:
            self.queue += [tuple(p) for p in reversed(scenario.route[:-1])] + [(0.0, 0.0)]
        self.after_settle = None
        self.min_obstacle_gap = math.inf
        self.max_counts_when_stopping = 0
        self.reduced = []  # (time, v, w, counts written at once) for commands the collision monitor cut
        self.events = []
        self.moved_while_gated = 0.0

    def log(self, now, text):
        self.events.append(f'{now:7.2f} {text}')

    def route_active(self):
        return bool(self.queue) or self.nav is not None or self.after_settle is not None

    def start_leg(self, now):
        if not self.queue or self.nav is not None or not self.gate.may_move or self.settle.active:
            return
        goal = self.queue.pop(0)
        self.nav = Navigator(self.cfg, goal, now)
        self.legs.append(Leg(goal, (self.plant.x, self.plant.y, self.plant.yaw), now))
        self.log(now, f'goal {goal}')

    def run(self):
        cfg = self.cfg
        steps = int(self.sc.time_limit / DT)
        controller_every = round(1.0 / cfg.controller_frequency / DT)
        smoother_every = round(1.0 / cfg.smoothing_frequency / DT)
        icp_every = round(ICP_PERIOD / DT)
        motor_every = round(MOTOR_PERIOD / DT)
        watch_every = round(WATCH_PERIOD / DT)
        previous_v = 0.0
        for step in range(1, steps + 1):
            now = step * DT
            # Serial link: counts reach the Arduino 10 ms after the write.
            while self.serial and self.serial[0][0] <= now:
                self.counts = self.serial.pop(0)[1]
            self.plant.step(self.counts, DT)
            accel = (self.plant.v - previous_v) / DT
            previous_v = self.plant.v
            self.motor.imu(self.plant.w + self.rng.gauss(0.0, 0.01), now)
            for ox, oy, radius in self.sc.obstacles:
                self.min_obstacle_gap = min(self.min_obstacle_gap,
                                            math.hypot(ox - self.plant.x, oy - self.plant.y) - radius - FOOTPRINT_RADIUS)
            if self.nav is None and not self.gate.may_move and self.gate.awaiting_confirmation:
                self.moved_while_gated += abs(self.plant.v) * DT
            if step % icp_every == 0:
                dropout = self.sc.icp_dropout
                if not (dropout and dropout[0] <= now < dropout[1]):
                    noisy = (self.plant.x + self.rng.gauss(0, 0.002), self.plant.y + self.rng.gauss(0, 0.002),
                             wrap(self.plant.yaw + self.rng.gauss(0, 0.002)))
                    self.icp.append((now + ICP_DELAY, now, noisy))
            while self.icp and self.icp[0][0] <= now:
                _, stamp, pose = self.icp.pop(0)
                self.prev_pose, self.pose, self.pose_stamp = (self.pose, self.pose_stamp), pose, stamp
            if step % watch_every == 0:
                self.watch(now)
            if self.nav is not None and step % controller_every == 0:
                self.control(now)
            if step % smoother_every == 0:
                self.smooth(now)
            if step % motor_every == 0:
                self.write(now, None)
            if self.legs and self.legs[-1].end_pose is None:
                turning = abs(self.smoother.last[1]) >= 0.05 or self.plant.s[0] * self.plant.s[1] < 0.0
                self.legs[-1].samples.append((now, self.plant.v, accel, self.smoother.last[0], self.monitor.state,
                                              turning))
            if not self.queue and self.nav is None and not self.settle.active and self.after_settle is None \
                    and self.legs and self.legs[-1].end_pose is not None:
                break
        self.finish(now)
        return self

    def write(self, now, command):
        if command is not None:
            self.motor.command(command[0], command[1], now)
        else:
            self.motor.tick(now)
        counts = self.motor.counts()
        if not self.serial or self.serial[-1][1] != counts:
            self.serial.append((now + 0.01, counts))
        return counts

    def watch(self, now):
        fresh = self.pose is not None and now - self.pose_stamp <= self.cfg.route_pose_age
        event = self.gate.update(now, self.pose_stamp if fresh else None, self.route_active())
        if event:
            self.log(now, f'localization {event}')
        if event == 'lost' and self.nav is not None:
            self.nav.done = 'held'
            self.end_goal(now)
        if self.sc.confirm_at is not None and now >= self.sc.confirm_at and self.gate.awaiting_confirmation and \
                self.gate.healthy:
            ok, message = self.gate.confirm()
            self.log(now, f'operator resume: {message}')
        if not self.gate.healthy:
            return
        if self.settle.active:
            result = self.settle.update(now, Pose(*self.pose) if fresh else None)
            if result:
                leg = self.legs[-1]
                leg.settle_time = now - leg.success_time
                leg.end_pose = (self.plant.x, self.plant.y, self.plant.yaw)
                self.log(now, f'{result} after {leg.settle_time:.1f} s')
                self.after_settle = None
        self.start_leg(now)

    def control(self, now):
        nav = self.nav
        nav.plan(self.pose, now)
        measured_w = 0.0
        if self.prev_pose and self.prev_pose[0] is not None and self.pose_stamp > self.prev_pose[1]:
            measured_w = wrap(self.pose[2] - self.prev_pose[0][2]) / (self.pose_stamp - self.prev_pose[1])
        command = nav.control(self.pose, self.pose_stamp, measured_w, now)
        if command is None:
            self.smoother.input(0.0, 0.0, now)  # publishZeroVelocity
            self.end_goal(now)
        else:
            self.smoother.input(command[0], command[1], now)

    def end_goal(self, now):
        nav, self.nav = self.nav, None
        leg = self.legs[-1]
        leg.result = nav.done
        self.log(now, f'goal {nav.done}')
        if nav.done == 'held':
            self.queue.insert(0, nav.goal)  # Resumed only after the operator confirms.
            leg.end_pose = (self.plant.x, self.plant.y, self.plant.yaw)
            return
        if nav.done != 'succeeded':
            self.queue.clear()
            leg.end_pose = (self.plant.x, self.plant.y, self.plant.yaw)
            return
        leg.success_time = now
        self.settle.start(now)
        self.after_settle = 'next'

    def smooth(self, now):
        out = self.smoother.update(now)
        if out is None:
            return
        self.monitor.scan(self.plant)
        v, w = self.monitor.filter(*out)
        counts = self.write(now, (v, w))
        if self.monitor.state != 'clear':
            self.reduced.append((now, v, w, counts))

    def finish(self, now):
        for leg in self.legs:
            if leg.end_pose is None:
                leg.end_pose = (self.plant.x, self.plant.y, self.plant.yaw)
                leg.result = leg.result or 'timeout'


def leg_metrics(leg, cfg):
    gx, gy = leg.goal
    sx, sy = leg.start_pose[0], leg.start_pose[1]
    length = math.hypot(gx - sx, gy - sy)
    ux, uy = ((gx - sx) / length, (gy - sy) / length) if length > 1e-6 else (1.0, 0.0)
    ex, ey = leg.end_pose[0] - gx, leg.end_pose[1] - gy
    speeds = [s[1] for s in leg.samples]
    # Steady cruise: the smoothed command has held the cruise speed for at least 1 s.
    cruise, held_since = [], None
    for t, v, _, v_cmd, _, _ in leg.samples:
        if v_cmd >= 0.98 * cfg.desired:
            held_since = t if held_since is None else held_since
            if t - held_since >= 1.0:
                cruise.append(v)
        else:
            held_since = None
    # Accelerations over 50 ms, normal driving only (no collision-monitor cut). Windows with a turn requested
    # or the sides still turning in opposite directions are kept apart: their speed changes come from the two
    # sides starting and stopping a turn in place at slightly different rates.
    accels, turn_accels = [], []
    window = round(0.05 / DT)
    for i in range(window, len(leg.samples), window):
        if leg.samples[i][4] == 'clear':
            turning = leg.samples[i - window][5] or leg.samples[i][5]
            (turn_accels if turning else accels).append(
                (leg.samples[i][1] - leg.samples[i - window][1]) / (window * DT))
    return {
        'length': length,
        'result': leg.result,
        'peak_speed': max(speeds) if speeds else 0.0,
        'cruise_mean': statistics.fmean(cruise) if cruise else math.nan,
        'cruise_spread': (max(cruise) - min(cruise)) if cruise else math.nan,
        'max_accel': max(accels, default=0.0),
        'max_decel': -min(accels, default=0.0),
        'turn_accel': max((abs(a) for a in turn_accels), default=0.0),
        'past_waypoint': ex * ux + ey * uy,
        'final_error': math.hypot(ex, ey),
        'settle': leg.settle_time,
        'duration': (leg.success_time - leg.start_time) if not math.isnan(leg.success_time) else math.nan,
    }


def scenarios():
    return [
        Scenario('straight 2 m', [(2.0, 0.0)]),
        Scenario('short leg 0.3 m', [(0.3, 0.0)]),
        Scenario('left turn', [(1.5, 0.0), (1.5, 1.5)]),
        Scenario('right turn', [(1.5, 0.0), (1.5, -1.5)]),
        Scenario('tight corner (135° left)', [(1.2, 0.0), (0.4, 0.8)]),
        Scenario('full return A→B→T→B→A→home', [(1.5, 0.0), (1.5, 1.2), (3.0, 1.2)], return_home=True,
                 time_limit=400.0),  # six legs; a robot crawling from calibration error needs the time
    ]


def summarize(runs, cfg, label):
    rows = []
    for name in dict.fromkeys(r.sc.name for r in runs):
        metrics = [leg_metrics(leg, cfg) for r in runs if r.sc.name == name for leg in r.legs]
        ok = sum(m['result'] == 'succeeded' for m in metrics)
        finite = lambda key: [m[key] for m in metrics if not math.isnan(m[key])]  # noqa: E731
        failures = sorted({m['result'] for m in metrics if m['result'] != 'succeeded'})
        rows.append((name, ok, len(metrics),
                     max(finite('peak_speed'), default=math.nan),
                     max(finite('cruise_spread'), default=math.nan),
                     max(finite('max_accel'), default=math.nan),
                     max(finite('max_decel'), default=math.nan),
                     max(finite('turn_accel'), default=math.nan),
                     max(finite('past_waypoint'), default=math.nan),
                     max(finite('final_error'), default=math.nan),
                     max(finite('settle'), default=math.nan), failures))
    print(f'\n{label}')
    print(f'{"scenario":30} {"legs ok":>8} {"peak m/s":>9} {"cruise±":>8} {"acc m/s²":>9} {"dec m/s²":>9} '
          f'{"turn a":>7} {"past wp m":>10} {"error m":>8} {"settle s":>9}')
    for name, ok, total, peak, spread, acc, dec, turn, past, error, settle, failures in rows:
        print(f'{name:30} {ok:>4}/{total:<3} {peak:9.3f} {spread:8.3f} {acc:9.2f} {dec:9.2f} {turn:7.2f} {past:10.3f} '
              f'{error:8.3f} {settle:9.1f}' + (f'  {", ".join(failures)}' if failures else ''))
    return rows


def safety_checks(cfg, lib, chassis):
    print('\nSafety scenarios')
    wall = [(1.6, y * 0.05, 0.04) for y in range(-6, 7)]  # a row of posts, 0.6 m wide
    for label, min_range in (('obstacle, ideal LiDAR (0.2 m cutoff)', 0.2), ('obstacle, 0.9 m LiDAR cutoff', 0.9)):
        run = Run(Scenario(label, [(3.0, 0.0)], obstacles=wall, lidar_min_range=min_range, time_limit=60.0),
                  cfg, lib, chassis, 1).run()
        stops = [counts for _, v, w, counts in run.reduced if abs(v) < 0.01 and abs(w) < 0.02]
        zero = sum(counts == (0, 0) for counts in stops)
        print(f'  {label}: closest gap {run.min_obstacle_gap:+.3f} m (negative is a collision), '
              f'{len(run.reduced)} commands cut by the collision monitor, {len(stops)} of them to a stop, '
              f'{zero} of those written to the wheels as zero at once')
    # A pause like the full run on 2026-12-08 (odom → base_link 2.35 s old while ICP kept tracking), no operator.
    run = Run(Scenario('icp pause', [(3.0, 0.0)], icp_dropout=(8.0, 10.25), time_limit=60.0), cfg, lib, chassis, 2).run()
    print(f'  ICP pause: no poses 8-10.25 s, no operator. Route result: {run.legs[-1].result}, '
          f'ended {math.hypot(3.0 - run.plant.x, run.plant.y):.2f} m from the goal')
    for event in run.events:
        print('    ' + event)
    # Longer than waypoint_return max_pose_age, so the route waits for the operator.
    sc = Scenario('stale localization', [(3.0, 0.0)], icp_dropout=(8.0, 13.0), confirm_at=25.0, time_limit=90.0)
    run = Run(sc, cfg, lib, chassis, 2).run()
    resumed = [e for e in run.events if 'goal (3.0, 0.0)' in e]
    print(f'  stale localization: ICP lost 8-13 s, operator resumes at 25 s. Distance moved while waiting for the '
          f'operator: {run.moved_while_gated:.3f} m. Goals sent at: {[e.split()[0] for e in resumed]} s')
    for event in run.events:
        print('    ' + event)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--params', default=str(REPO / 'nav2_config' / 'nav2_params.yaml'))
    parser.add_argument('--motor-src', default=str(REPO / 'src' / 'motor_interface' / 'src'))
    parser.add_argument('--old-motor-src', help='Headers of an earlier commit. Simulates its arduino_interface loop.')
    parser.add_argument('--build-dir', default=str(HERE / '.build'))
    parser.add_argument('--seeds', type=int, default=5)
    parser.add_argument('--sensitivity', action='store_true', help='Also vary friction, rolling friction and lag.')
    args = parser.parse_args()

    old = args.old_motor_src is not None
    lib = load_bridge(args.old_motor_src if old else args.motor_src, pathlib.Path(args.build_dir), old)
    cfg = load_config(args.params)
    print(f'Simulation only. Params {args.params}, motor code {"old" if old else "current"}.')
    print(f'Cruise {cfg.desired} m/s, approach floor {cfg.min_approach} m/s over {cfg.approach_dist} m, '
          f'goal tolerance {cfg.xy_tolerance} m, smoother accel {cfg.max_accel[0]} decel {cfg.max_decel[0]} m/s².')

    def chassis_for(seed, base):
        rng = random.Random(seed)
        return replace(base, breakaway_scale=(rng.uniform(0.98, 1.02), rng.uniform(0.98, 1.02)),
                       slope_scale=(rng.uniform(0.9, 1.1), rng.uniform(0.9, 1.1)),
                       drift=rng.uniform(-0.03, 0.03), turn_scale=rng.uniform(0.9, 1.1))

    variants = [('Nominal chassis: calibration within 2 %, tau 1.0 s', CHASSIS),
                ('Measured floor 2026-12-08: starts at 38, rolls at 18 + 170 x speed', MEASURED)]
    if args.sensitivity:
        variants += [
            ('Breakaway 5 % lower than calibrated', replace(CHASSIS, breakaway_scale=(0.95, 0.95))),
            ('Breakaway 5 % higher than calibrated', replace(CHASSIS, breakaway_scale=(1.05, 1.05))),
            ('Rolling friction 10 % below breakaway', replace(CHASSIS, kinetic=0.9)),
            ('Faster drivetrain, tau 0.4 s', replace(CHASSIS, tau=0.4)),
        ]
    for label, base in variants:
        runs = []
        for sc in scenarios():
            for seed in range(args.seeds):
                chassis = chassis_for(seed, base)
                if base is not CHASSIS:
                    chassis = replace(chassis, breakaway_scale=base.breakaway_scale, kinetic=base.kinetic, tau=base.tau,
                                      slope_scale=tuple(a * b for a, b in zip(chassis.slope_scale, base.slope_scale)))
                runs.append(Run(sc, cfg, lib, chassis, seed).run())
        summarize(runs, cfg, label)
    safety_checks(cfg, lib, CHASSIS)


if __name__ == '__main__':
    main()
