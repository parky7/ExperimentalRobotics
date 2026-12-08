#!/usr/bin/env python3
"""Measures the wheel counts at which the robot starts and stops rolling, and its speed in between.

For lab staff, after the pre-run checks, with the physical stop in hand and at least 3 m clear ahead. Run the motor
node in calibration mode (nav2_config/drive_calibration.yaml), so each command on /cmd_vel_nav becomes
1000 x speed counts on both sides. This script refuses to run otherwise.

It raises the command by `step` every `hold` seconds until /icp_odom shows the robot rolling. It holds that command
for `hold` seconds to measure the speed, then lowers it a step at a time until the robot stops. It sends zero and
exits when it is done, after `max_distance` m, after `max_time` s, when odometry goes stale, or on Ctrl+C.
Record the run with tools/record_trial.sh route drive-steps and send the folder.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import math


@dataclass
class Staircase:
    """The command sequence, free of ROS so it can be tested. Times in s, speeds in m/s."""
    start: float = 0.020
    step: float = 0.005
    hold: float = 3.0
    max_command: float = 0.090
    max_distance: float = 2.0
    max_time: float = 120.0
    moving_speed: float = 0.03  # Rolling once odometry shows this for confirm s.
    stopped_speed: float = 0.01
    confirm: float = 0.5
    command: float = 0.0
    phase: str = 'up'  # up, measure, down, done
    reason: str = ''
    breakaway: float | None = None  # Command at which it started rolling.
    rolling_stop: float | None = None  # Command at which it stopped again.
    speeds: dict = field(default_factory=dict)  # Command -> speeds seen in the second half of its hold.
    _t0: float | None = None
    _step_since: float = 0.0
    _cond_since: float | None = None

    def update(self, now: float, speed: float | None, distance: float) -> float:
        """Feeds one odometry sample; speed is None when it is stale. Returns the command to publish."""
        if self.phase == 'done':
            return 0.0
        if self._t0 is None:
            self._t0 = self._step_since = now
            self.command = self.start
        if speed is None:
            return self._finish('odometry stale')
        if distance > self.max_distance:
            return self._finish(f'drove {distance:.2f} m, the limit')
        if now - self._t0 > self.max_time:
            return self._finish('time limit')
        held = now - self._step_since
        if held >= self.hold / 2:
            self.speeds.setdefault(round(self.command, 4), []).append(speed)

        if self.phase == 'up':
            if self._sustained(now, speed >= self.moving_speed):
                self.breakaway = self.command
                self._next('measure', now, self.command)
            elif held >= self.hold:
                if self.command + self.step > self.max_command + 1e-9:
                    return self._finish('reached max_command without rolling')
                self._next('up', now, self.command + self.step)
        elif self.phase == 'measure':
            if held >= self.hold:
                self._next('down', now, self.command - self.step)
        elif self.phase == 'down':
            if self._sustained(now, speed <= self.stopped_speed):
                self.rolling_stop = self.command
                return self._finish('stopped rolling')
            if held >= self.hold:
                if self.command - self.step < self.step / 2:
                    return self._finish('reached zero')
                self._next('down', now, self.command - self.step)
        return self.command

    def _sustained(self, now, condition):
        if not condition:
            self._cond_since = None
            return False
        if self._cond_since is None:
            self._cond_since = now
        return now - self._cond_since >= self.confirm

    def _next(self, phase, now, command):
        self.phase, self.command, self._step_since, self._cond_since = phase, round(command, 4), now, None

    def _finish(self, reason):
        self.phase, self.reason, self.command = 'done', reason, 0.0
        return 0.0

    def report(self) -> str:
        lines = [f'Finished: {self.reason}.', 'command m/s   counts   median speed m/s (second half of each hold)']
        for command in sorted(self.speeds):
            values = sorted(self.speeds[command])
            lines.append(f'{command:11.3f} {command * 1000 + 1:8.0f}   {values[len(values) // 2]:.3f}')
        if self.breakaway is not None:
            lines.append(f'Started rolling at {self.breakaway * 1000 + 1:.0f} counts.')
        if self.rolling_stop is not None:
            lines.append(f'Stopped rolling at {self.rolling_stop * 1000 + 1:.0f} counts.')
        return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--reverse', action='store_true', help='Drive backwards instead.')
    for name, default in (('start', 0.020), ('step', 0.005), ('hold', 3.0), ('max_command', 0.090),
                          ('max_distance', 2.0)):
        parser.add_argument('--' + name.replace('_', '-'), type=float, default=default)
    args = parser.parse_args()

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rcl_interfaces.srv import GetParameters
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node('drive_steps')
    log = node.get_logger()
    publisher = node.create_publisher(Twist, '/cmd_vel_nav', 10)

    # Refuse unless the motor node is in calibration mode, where commands map to known counts.
    client = node.create_client(GetParameters, '/motor_interface/get_parameters')
    if not client.wait_for_service(timeout_sec=5.0):
        log.error('The motor node is not running. Start it in calibration mode first.')
        return 1
    names = ['left_breakaway', 'right_breakaway', 'left_counts_per_mps', 'right_counts_per_mps']
    future = client.call_async(GetParameters.Request(names=names))
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    values = [v.double_value if v.type == 3 else float(v.integer_value) for v in future.result().values] \
        if future.result() else []
    if len(values) != 4 or max(values[:2]) > 1.0 or values[2:] != [1000.0, 1000.0]:
        log.error(f'The motor node is not in calibration mode ({dict(zip(names, values))}). '
                  'Load nav2_config/drive_calibration.yaml after nav2_params.yaml.')
        return 1

    plan = Staircase(start=args.start, step=args.step, hold=args.hold, max_command=args.max_command,
                     max_distance=args.max_distance)
    sign = -1.0 if args.reverse else 1.0
    state = {'odom': None, 'origin': None}

    def on_odom(msg):
        p = msg.pose.pose.position
        state['odom'] = (node.get_clock().now().nanoseconds / 1e9, p.x, p.y)
        if state['origin'] is None:
            state['origin'] = (p.x, p.y)

    node.create_subscription(Odometry, '/icp_odom', on_odom, qos_profile_sensor_data)
    history = []  # (time, x, y) for speed over the last 0.5 s.

    def tick():
        now = node.get_clock().now().nanoseconds / 1e9
        odom = state['odom']
        speed = distance = None
        if odom is not None and now - odom[0] < 1.0:  # ICP gaps of 0.65 s were seen on 2026-12-08.
            if not history or history[-1] != odom:
                history.append(odom)
            while len(history) > 2 and history[-1][0] - history[0][0] > 0.5:
                history.pop(0)
            a, b = history[0], history[-1]
            speed = math.hypot(b[1] - a[1], b[2] - a[2]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
            distance = math.hypot(odom[1] - state['origin'][0], odom[2] - state['origin'][1])
        previous = plan.phase
        command = plan.update(now, speed, distance or 0.0)
        twist = Twist()
        twist.linear.x = sign * command
        publisher.publish(twist)
        if plan.phase != previous or int(now * 10) % 10 == 0:
            log.info(f'{plan.phase:8s} command {command:.3f} m/s ({command * 1000 + 1:.0f} counts), '
                     f'speed {speed if speed is not None else float("nan"):.3f} m/s')

    # Start only once odometry is arriving, or the first tick would see none and stop as stale.
    deadline = node.get_clock().now().nanoseconds / 1e9 + 10.0
    while rclpy.ok() and state['odom'] is None and node.get_clock().now().nanoseconds / 1e9 < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if state['odom'] is None:
        log.error('No /icp_odom within 10 s. Is the mapping stack running? Nothing was sent.')
        node.destroy_node()
        rclpy.try_shutdown()
        return 1
    log.info('Odometry is arriving. Starting.')
    node.create_timer(0.1, tick)
    try:
        while rclpy.ok() and plan.phase != 'done':
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        plan._finish('Ctrl+C')
    finally:
        for _ in range(20):  # 2 s of zero, so the smoother stops at once instead of after its timeout.
            publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.1)
        print(plan.report())
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
