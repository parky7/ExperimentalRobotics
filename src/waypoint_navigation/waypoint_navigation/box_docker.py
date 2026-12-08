"""Docks the robot to the brown box found by the perception node. docking.py has the sequence.

Actions, using the nav2_msgs types:
  /box_docker/dock    DockRobot. The goal fields are ignored. The camera finds the box.
  /box_docker/undock  UndockRobot. Backs straight out after the last dock.

Inputs are /object_pose from image_converter and the odom → base_link transform. Velocity goes to /cmd_vel_nav,
so the velocity smoother and collision monitor still sit between this node and the motors.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, fields
from math import atan2, hypot, isfinite
import traceback

from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import DockRobot, UndockRobot
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from waypoint_navigation.docking import (
    DOCK_ACTION, UNDOCK_ACTION, Detection, Docking, DockingError, DockingParams, FAILED_TO_CONTROL, Pose2D, Tick,
    wrap,
)

DOCK_NOT_VALID = 902
UNKNOWN = 999


def yaw_from_quaternion(q):
    return atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def seconds(time):
    return time.nanoseconds / 1e9


@dataclass(frozen=True)
class Outcome:
    status: str  # succeeded, aborted or canceled
    code: int
    message: str


@dataclass
class Job:
    handle: object
    docking: Docking
    steps: object  # The Docking generator.
    done: Future
    started: Time
    docking_in: bool  # True to dock, False to undock.
    last_feedback: Time


class BoxDocker(Node):
    def __init__(self):
        super().__init__('box_docker')
        # Accept whole numbers for the decimal parameters.
        loose = ParameterDescriptor(dynamic_typing=True)
        for item in fields(DockingParams):
            default = list(item.default) if isinstance(item.default, tuple) else item.default
            self.declare_parameter(item.name, default, loose)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_dock_time', 120.0, loose)
        cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel_nav').value
        detection_topic = self.declare_parameter('detection_topic', '/object_pose').value
        control_rate = float(self.declare_parameter('control_rate', 20.0, loose).value)

        self._cmd = self.create_publisher(Twist, cmd_vel_topic, 10)
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self._markers = self.create_publisher(MarkerArray, '~/markers', latched)
        self.create_subscription(PoseWithCovarianceStamped, detection_topic, self._on_detection, 10)
        self._tf = Buffer(node=self)
        self._tf_listener = TransformListener(self._tf, self)
        self._pending = deque(maxlen=100)  # (received, message) waiting for TF at the image time.
        self._job = None
        self._busy = False
        self._last_dock = None  # (target, start distance, pose when docking ended), for undocking.
        self._shown = None

        self._dock_server = ActionServer(
            self, DockRobot, DOCK_ACTION, execute_callback=self._execute_dock,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self._undock_server = ActionServer(
            self, UndockRobot, UNDOCK_ACTION, execute_callback=self._execute_undock,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(1.0 / control_rate, self._on_timer)
        self.get_logger().info(f'Ready to dock. Send a goal to {DOCK_ACTION}.')

    # Actions

    def _on_goal(self, _goal):
        if self._busy:
            self.get_logger().warning('Already docking or undocking. Rejecting the new goal.')
            return GoalResponse.REJECT
        self._busy = True
        return GoalResponse.ACCEPT

    async def _execute_dock(self, handle):
        try:
            outcome = await self._start(handle, docking_in=True)
        finally:
            self._busy = False
        return self._result(DockRobot.Result(), handle, outcome)

    async def _execute_undock(self, handle):
        try:
            outcome = await self._start(handle, docking_in=False)
        finally:
            self._busy = False
        return self._result(UndockRobot.Result(), handle, outcome)

    def _start(self, handle, *, docking_in):
        done = Future()
        try:
            docking = Docking(self._params(), log=self.get_logger().info, warn=self.get_logger().warning)
        except (ValueError, TypeError) as error:
            done.set_result(Outcome('aborted', UNKNOWN, f'Invalid docking parameter. {error}'))
            return done

        if docking_in:
            self._last_dock = None
            self._pending.clear()
            self._clear_markers()
            steps = docking.dock()
        else:
            refusal = self._undock_refusal()
            if refusal is not None:
                done.set_result(refusal)
                return done
            if self._last_dock is None:
                done.set_result(Outcome('succeeded', 0, 'Not docked. Nothing to undo.'))
                return done
            target, start_distance, _ = self._last_dock
            steps = docking.undock(target, start_distance)

        steps.send(None)
        now = self.get_clock().now()
        self._job = Job(handle, docking, steps, done, now, docking_in, now)
        return done

    def _undock_refusal(self):
        if self._last_dock is None:
            return None
        _, _, ended = self._last_dock
        pose, _ = self._robot_pose()
        if pose is None:
            return Outcome('aborted', FAILED_TO_CONTROL, 'No odom → base_link transform.')
        if hypot(pose.x - ended.x, pose.y - ended.y) > 0.3 or abs(wrap(pose.yaw - ended.yaw)) > 0.5:
            self._last_dock = None
            return Outcome(
                'aborted', DOCK_NOT_VALID, 'The robot has moved since docking. Drive it clear by hand or dock again.')
        return None

    @staticmethod
    def _result(result, handle, outcome):
        result.success = outcome.status == 'succeeded'
        result.error_code = outcome.code
        if hasattr(result, 'error_msg'):  # Added to nav2_msgs during the Jazzy release.
            result.error_msg = outcome.message
        if outcome.status == 'succeeded':
            handle.succeed()
        elif outcome.status == 'canceled':
            handle.canceled()
        else:
            handle.abort()
        return result

    # Control loop

    def _on_timer(self):
        job = self._job
        if job is None:
            return
        now = self.get_clock().now()
        if job.handle.is_cancel_requested:
            self._finish(Outcome('canceled', 0, 'Canceled.'))
            return
        limit = float(self.get_parameter('max_dock_time').value)
        if seconds(now - job.started) > limit:
            self._finish(Outcome('aborted', FAILED_TO_CONTROL, f'Took longer than {limit:.0f} s.'))
            return
        if job.docking_in:
            self._convert_detections(job.docking, now)
        pose, stamp = self._robot_pose()
        try:
            linear, angular = job.steps.send(Tick(seconds(now), pose, stamp))
        except StopIteration as finished:
            self._finish(Outcome('succeeded', 0, finished.value or 'Done.'))
            return
        except DockingError as error:
            self._finish(Outcome('aborted', error.code, str(error)))
            return
        except Exception as error:  # Stop the robot even on a bug, and keep the action servers up.
            self.get_logger().error(traceback.format_exc())
            self._finish(Outcome('aborted', UNKNOWN, f'Docking stopped on an internal error: {error!r}'))
            return
        self._publish(linear, angular)
        self._show(job.docking)
        if job.docking_in and seconds(now - job.last_feedback) >= 0.5:
            job.last_feedback = now
            feedback = DockRobot.Feedback()
            feedback.state = (
                DockRobot.Feedback.INITIAL_PERCEPTION if job.docking.measuring else DockRobot.Feedback.CONTROLLING)
            feedback.docking_time = Duration(nanoseconds=(now - job.started).nanoseconds).to_msg()
            job.handle.publish_feedback(feedback)

    def _finish(self, outcome):
        job, self._job = self._job, None
        self._publish(0.0, 0.0)
        job.steps.close()
        docking = job.docking
        if job.docking_in and docking.target is not None and docking.start_distance is not None:
            pose, _ = self._robot_pose()
            self._last_dock = (docking.target, docking.start_distance, pose or docking.pose)
        elif not job.docking_in:
            if outcome.status == 'succeeded':
                self._last_dock = None
            elif self._last_dock is not None:  # Allow another try from where it stopped.
                pose, _ = self._robot_pose()
                target, start_distance, ended = self._last_dock
                self._last_dock = (target, start_distance, pose or ended)
        action = 'Docking' if job.docking_in else 'Undocking'
        if outcome.status == 'succeeded':
            self.get_logger().info(f'{action} finished. {outcome.message}')
        elif outcome.status == 'canceled':
            self.get_logger().warning(f'{action} canceled. Robot stopped.')
        else:
            self.get_logger().error(f'{action} failed. {outcome.message} Robot stopped.')
        job.done.set_result(outcome)

    def _robot_pose(self):
        try:
            tf = self._tf.lookup_transform(
                self.get_parameter('odom_frame').value, self.get_parameter('base_frame').value, Time())
        except TransformException:
            return None, 0.0
        t = tf.transform
        pose = Pose2D(t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation))
        return pose, seconds(Time.from_msg(tf.header.stamp))

    def _publish(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self._cmd.publish(msg)

    # Camera

    def _on_detection(self, msg):
        if self._job is not None and self._job.docking_in:
            self._pending.append((self.get_clock().now(), msg))

    def _convert_detections(self, docking, now):
        """Move detections into odom using the robot pose at the image time, once TF has caught up."""
        odom = self.get_parameter('odom_frame').value
        waiting = deque(maxlen=self._pending.maxlen)
        while self._pending:
            received, msg = self._pending.popleft()
            try:
                tf = self._tf.lookup_transform(odom, msg.header.frame_id, Time.from_msg(msg.header.stamp))
            except TransformException:
                if seconds(now - received) < 1.0:
                    waiting.append((received, msg))
                continue
            pose = do_transform_pose(msg.pose.pose, tf)
            variance = msg.pose.covariance[35]  # Yaw. Large when perception could not fit the face.
            measured = isfinite(variance) and 0.0 <= variance <= docking.p.max_face_std ** 2
            face = yaw_from_quaternion(pose.orientation) if measured else None
            docking.add_detection(Detection(seconds(received), pose.position.x, pose.position.y, face))
        self._pending = waiting

    # RViz

    def _clear_markers(self):
        clear = Marker()
        clear.header.frame_id = self.get_parameter('odom_frame').value
        clear.action = Marker.DELETEALL
        self._markers.publish(MarkerArray(markers=[clear]))
        self._shown = None

    def _show(self, docking):
        """Draw the approach axis and where base_link should stop."""
        target = docking.target
        if target is None or target is self._shown:
            return
        self._shown = target
        start_x, start_y = target.axis_point(max(docking.start_distance or 0.0, docking.p.dock_distance + 0.3))
        axis = self._marker(0, Marker.ARROW, (1.0, 0.45, 0.0))
        axis.points = [Point(x=start_x, y=start_y, z=0.1), Point(x=target.x, y=target.y, z=0.1)]
        axis.scale.x, axis.scale.y, axis.scale.z = 0.03, 0.08, 0.10
        goal = self._marker(1, Marker.CYLINDER, (0.10, 0.75, 0.20))
        goal.pose.position.x, goal.pose.position.y = target.axis_point(docking.p.dock_distance)
        goal.pose.position.z = 0.1
        goal.scale.x = goal.scale.y = 0.12
        goal.scale.z = 0.02
        self._markers.publish(MarkerArray(markers=[axis, goal]))

    def _marker(self, index, kind, color):
        marker = Marker()
        marker.header.frame_id = self.get_parameter('odom_frame').value
        marker.ns = 'box_dock'
        marker.id = index
        marker.type = kind
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        return marker

    def stop(self):
        if self._job is not None:
            self._publish(0.0, 0.0)

    def _params(self):
        values = {}
        for item in fields(DockingParams):
            value = self.get_parameter(item.name).value
            if isinstance(item.default, tuple):
                values[item.name] = tuple(float(v) for v in value)
            elif isinstance(item.default, int):
                values[item.name] = int(value)
            else:
                values[item.name] = float(value)
        return DockingParams(**values)


def main(args=None):
    rclpy.init(args=args)
    node = BoxDocker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
