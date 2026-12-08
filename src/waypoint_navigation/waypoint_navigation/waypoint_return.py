from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from math import atan2, cos, floor, hypot, isfinite, sin

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from nav_msgs.msg import OccupancyGrid, Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rtabmap_msgs.srv import ResetPose
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from waypoint_navigation.docking import DOCK_ACTION, UNDOCK_ACTION


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float | None = None
    # Driving direction for this leg. None picks the one that needs less turning.
    reverse: bool | None = field(default=None, compare=False)


def yaw_from_quaternion(q):
    return atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointReturn(Node):
    def __init__(self):
        super().__init__('waypoint_return')
        self.declare_parameter('max_pose_age', 1.0)
        self.declare_parameter('enable_icp_recovery', False)
        self.declare_parameter('waypoint_position_tree', '')
        self.declare_parameter('reverse_return_tree', '')
        self.declare_parameter('dock_at_turnaround', False)
        self.declare_parameter('dock_dwell', 3.0)  # Seconds to stay docked before backing out.
        self._map = None
        self._tf = Buffer(node=self)
        self._tf_listener = TransformListener(self._tf, self)
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._dock = ActionClient(self, DockRobot, DOCK_ACTION)
        self._undock = ActionClient(self, UndockRobot, UNDOCK_ACTION)
        self._docking = None  # 'dock', 'dwell' or 'undock' while at the turnaround point. Holds back the return.
        self._dock_handle = None
        self._dwell_timer = None
        self._pending: deque[Waypoint] = deque()
        self._visited: list[Waypoint] = []
        self._reversed_legs: list[bool] = []  # Driving direction of each finished outbound leg.
        self._home = None
        self._active = None
        self._active_reverse = False
        self._goal_handle = None
        self._turnaround = None
        self._returning = False
        self._cancel_requested = False
        self._holding = False  # Stopping the active goal, to resume it when localization returns.
        self._tf_ready = False
        self._healthy_since = None
        self._reset_future = None
        self._resume_after = None

        snapshot_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, snapshot_qos)
        self._markers = self.create_publisher(MarkerArray, '~/markers', snapshot_qos)
        self._trace = Path()
        self._trace.header.frame_id = 'map'
        self._trace_publisher = self.create_publisher(Path, '~/trace', snapshot_qos)
        self.create_subscription(PointStamped, '/clicked_point', self._on_waypoint, 10)
        self.create_subscription(PointStamped, '/turnaround_point', self._on_turnaround, 10)
        self.create_service(Trigger, '~/cancel', self._cancel_mission)
        self.create_timer(0.2, self._watch_tf)
        if self.get_parameter('enable_icp_recovery').value:
            self._reset_icp = self.create_client(ResetPose, '/rtabmap/icp_odometry/reset_odom_to_pose')
            self.create_subscription(PoseWithCovarianceStamped, '~/recovery_pose', self._recover_icp, 1)
        self.get_logger().info('Waiting for a live map and RViz waypoint clicks.')

    def _on_map(self, msg):
        self._map = msg

    def _on_waypoint(self, msg):
        self._queue_click(msg, turnaround=False)

    def _on_turnaround(self, msg):
        self._queue_click(msg, turnaround=True)

    def _queue_click(self, msg, *, turnaround):
        if not self._tf_ready:
            self.get_logger().warning('Wait for fresh map → odom → base_link transforms before selecting a route.')
            return
        if self._turnaround is not None or self._cancel_requested:
            self.get_logger().warning('Wait for the current mission to finish before adding points.')
            return
        if msg.header.frame_id != 'map':
            self.get_logger().warning('Set the RViz Fixed Frame to map before selecting points.')
            return
        x, y = msg.point.x, msg.point.y
        if not (isfinite(x) and isfinite(y) and self._is_free(x, y)):
            self.get_logger().warning('Select a known free cell on the live map.')
            return

        waypoint = Waypoint(x, y)
        self._pending.append(waypoint)
        if turnaround:
            self._turnaround = waypoint
        self._send_next_goal()
        self._publish_markers()

    def _is_free(self, x, y):
        grid = self._map
        if grid is None or grid.header.frame_id != 'map' or grid.info.resolution <= 0.0:
            return False

        origin = grid.info.origin
        yaw = yaw_from_quaternion(origin.orientation)
        dx, dy = x - origin.position.x, y - origin.position.y
        column = floor((cos(yaw) * dx + sin(yaw) * dy) / grid.info.resolution)
        row = floor((-sin(yaw) * dx + cos(yaw) * dy) / grid.info.resolution)
        if not (0 <= column < grid.info.width and 0 <= row < grid.info.height):
            return False
        index = row * grid.info.width + column
        return index < len(grid.data) and grid.data[index] == 0

    def _fresh_transform(self, target, source, *, allow_future=False):
        tf = self._tf.lookup_transform(target, source, Time())
        clock = self.get_clock()
        stamp = Time.from_msg(tf.header.stamp, clock_type=clock.clock_type)
        age_seconds = (clock.now() - stamp).nanoseconds / 1e9
        min_age = -0.2 if allow_future else 0.0  # RTAB-Map future-dates map → odom slightly.
        if stamp.nanoseconds == 0 or not min_age <= age_seconds <= self.get_parameter('max_pose_age').value:
            raise ValueError(f'{source} → {target} has an invalid timestamp or is {age_seconds:.2f} s old.')
        return tf, stamp

    def _robot_pose(self):
        tf, _ = self._fresh_transform('map', 'base_link')
        translation = tf.transform.translation
        yaw = yaw_from_quaternion(tf.transform.rotation)
        return Waypoint(translation.x, translation.y, yaw)

    def _watch_tf(self):
        if self._reset_future is not None:
            return
        try:
            tf, stamp = self._fresh_transform('map', 'base_link')
            if self._resume_after is not None and stamp <= self._resume_after:
                raise ValueError('Waiting for odometry published after the ICP reset.')
        except (TransformException, ValueError) as error:
            if self._tf_ready:
                self.get_logger().error(f'Localization lost. {error} Stopping until it recovers.')
            self._tf_ready = False
            self._healthy_since = None
            if self._active is not None:
                self._hold_route()
            return

        now = self.get_clock().now()
        if self._healthy_since is None:
            self._healthy_since = now
        if (
            not self._tf_ready and stamp > self._healthy_since and
            (now - self._healthy_since).nanoseconds >= 1_000_000_000
        ):
            self._tf_ready = True
            self._resume_after = None
            if self._pending:
                self.get_logger().warning('Localization is ready. Resuming the route.')
                self._send_next_goal()
                self._publish_markers()
            else:
                self.get_logger().info('Localization is ready. Select a new waypoint in RViz.')
        if self._tf_ready:
            self._record_trace(tf.transform)

    def _record_trace(self, transform):
        x, y = transform.translation.x, transform.translation.y
        if self._trace.poses:
            last = self._trace.poses[-1].pose.position
            if hypot(x - last.x, y - last.y) < 0.05:
                return
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.05  # Draw above the map.
        pose.pose.orientation = transform.rotation
        self._trace.poses.append(pose)
        del self._trace.poses[:-2000]  # Keep the last 100 m.
        self._trace_publisher.publish(self._trace)

    def _hold_route(self):
        if self._holding or self._cancel_requested:
            return
        self._holding = True
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async().add_done_callback(self._on_cancel_response)

    def _recover_icp(self, msg):
        # This topic is only for an operator-supplied pose after securing the robot.
        if self._tf_ready or self._active is not None or self._reset_future is not None:
            self.get_logger().warning('ICP recovery requires a TF fault and an idle waypoint coordinator.')
            return
        now = self.get_clock().now()
        stamp = Time.from_msg(msg.header.stamp, clock_type=now.clock_type)
        if msg.header.frame_id != 'map' or not 0 <= (now - stamp).nanoseconds <= 2_000_000_000:
            self.get_logger().warning('Recovery requires a fresh pose in the map frame.')
            return
        pose = msg.pose.pose
        q = pose.orientation
        if not (
            isfinite(pose.position.x) and isfinite(pose.position.y) and
            self._is_free(pose.position.x, pose.position.y) and
            isfinite(q.z) and isfinite(q.w) and abs(q.z * q.z + q.w * q.w - 1.0) < 0.01 and
            abs(q.x) < 0.01 and abs(q.y) < 0.01
        ):
            self.get_logger().warning('Set a planar recovery pose at the robot’s actual location in known free space.')
            return
        try:
            map_to_odom, _ = self._fresh_transform('odom', 'map', allow_future=True)
        except (TransformException, ValueError) as error:
            self.get_logger().error(f'Cannot recover ICP without a fresh map-to-odom reference. {error}')
            return
        if not self._reset_icp.service_is_ready():
            self.get_logger().error('ICP reset service is unavailable. Check that ICP odometry is running.')
            return

        seed = do_transform_pose(pose, map_to_odom)
        request = ResetPose.Request(x=seed.position.x, y=seed.position.y, yaw=yaw_from_quaternion(seed.orientation))
        self._reset()
        self._healthy_since = None
        self._resume_after = now
        self._reset_future = self._reset_icp.call_async(request)
        self._reset_future.add_done_callback(self._on_icp_reset)
        self.get_logger().warning('ICP reset requested. Waiting for fresh TF before accepting a new route.')

    def _on_icp_reset(self, future):
        self._reset_future = None
        try:
            future.result()
        except Exception as error:
            self.get_logger().error(f'ICP reset failed. {error}')

    def _send_next_goal(self):
        if self._active is not None or not self._pending or not self._tf_ready:
            return  # _watch_tf sends the goal when localization is ready.
        if self._docking is not None:
            return  # The return starts after the robot backs away from the box.

        waypoint = self._pending.popleft()
        if not self._nav.server_is_ready():
            self._abort('Nav2 is unavailable. Wait for navigation bringup and select a new route.')
            return
        if not self._is_free(waypoint.x, waypoint.y):
            self._abort(f'Waypoint ({waypoint.x:.2f}, {waypoint.y:.2f}) is no longer free.')
            return
        try:
            robot = self._robot_pose()
        except (TransformException, ValueError) as error:
            self._abort(f'Current robot pose unavailable. {error}')
            return
        if self._home is None:
            self._home = robot
            self._trace.poses.clear()  # Each route starts a new trace.
            self.get_logger().info(f'Home recorded at ({robot.x:.2f}, {robot.y:.2f}).')

        dx, dy = waypoint.x - robot.x, waypoint.y - robot.y
        reverse_tree = self.get_parameter('reverse_return_tree').value
        reverse = waypoint.reverse
        if reverse is None:
            # Reverse to points behind the robot. Prefer forward for points directly to the side.
            reverse = bool(reverse_tree) and cos(atan2(dy, dx) - robot.yaw) < -0.1
        if reverse:
            yaw = robot.yaw
        elif waypoint.yaw is None:
            yaw = atan2(dy, dx) if hypot(dx, dy) > 0.01 else robot.yaw
        else:
            yaw = waypoint.yaw
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = waypoint.x
        pose.pose.position.y = waypoint.y
        pose.pose.orientation.z = sin(yaw / 2.0)
        pose.pose.orientation.w = cos(yaw / 2.0)
        goal = NavigateToPose.Goal()
        goal.pose = pose
        if reverse:
            goal.behavior_tree = reverse_tree
        elif waypoint.yaw is None:
            goal.behavior_tree = self.get_parameter('waypoint_position_tree').value

        self._active = waypoint
        self._active_reverse = reverse
        leg = 'Return' if self._returning else 'Outbound'
        direction = 'in reverse' if reverse else 'forward'
        self.get_logger().info(f'{leg} goal at ({waypoint.x:.2f}, {waypoint.y:.2f}), driving {direction}.')
        self._nav.send_goal_async(goal).add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self._abort(f'Nav2 goal request failed. {error}')
            return
        if not handle.accepted:
            self._abort('Nav2 rejected the waypoint.')
            return

        self._goal_handle = handle
        handle.get_result_async().add_done_callback(self._on_goal_result)
        if self._cancel_requested or self._holding:
            handle.cancel_goal_async().add_done_callback(self._on_cancel_response)

    def _on_goal_result(self, future):
        if self._cancel_requested:
            self._reset()
            self.get_logger().info('Active goal ended. Queued waypoints cleared.')
            return
        try:
            result = future.result()
        except Exception as error:
            self._abort(f'Nav2 result request failed. {error}')
            return
        holding, self._holding = self._holding, False
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code != NavigateToPose.Result.NONE
        ):
            if holding or not self._tf_ready:
                self._pending.appendleft(self._active)
                self._active = None
                self._goal_handle = None
                self._send_next_goal()
                self._publish_markers()
                return
            self._abort(
                f'Waypoint failed (status {result.status}, error {result.result.error_code}). '
                f'{result.result.error_msg}'
            )
            return

        waypoint = self._active
        self._active = None
        self._goal_handle = None
        if self._returning:
            if not self._pending:
                self._publish_markers()
                self._reset(keep_markers=True)  # Show the finished route until the next one starts.
                self.get_logger().info('Reached home.')
                return
        else:
            self._reversed_legs.append(self._active_reverse)
            if waypoint is self._turnaround:
                self._returning = True
                self._queue_return()
                if self.get_parameter('dock_at_turnaround').value:
                    self._start_docking()
                else:
                    self.get_logger().info('Reached the turnaround point. Returning home.')
            else:
                self._visited.append(waypoint)

        self._send_next_goal()
        self._publish_markers()

    def _queue_return(self):
        stops = reversed([self._home, *self._visited])
        if not self.get_parameter('reverse_return_tree').value:
            self._pending.extend(stops)
            return
        # Undo each leg in the opposite driving direction, so the chassis never has to turn around.
        self._pending.extend(
            Waypoint(stop.x, stop.y, reverse=not reverse)
            for stop, reverse in zip(stops, reversed(self._reversed_legs))
        )

    def _start_docking(self):
        if not self._dock.server_is_ready():
            self.get_logger().error(
                'Reached the turnaround point, but the box docker is not running. Returning without docking.')
            return
        self.get_logger().info('Reached the turnaround point. Docking to the box before returning.')
        self._docking = 'dock'
        goal = DockRobot.Goal()
        goal.use_dock_id = False
        goal.navigate_to_staging_pose = False
        self._dock.send_goal_async(goal).add_done_callback(self._on_dock_response)

    def _start_undock(self):
        if not self._undock.server_is_ready():
            self.get_logger().error('The box docker stopped. Returning without backing out first.')
            self._finish_docking()
            return
        self._docking = 'undock'
        self._undock.send_goal_async(UndockRobot.Goal()).add_done_callback(self._on_dock_response)

    def _on_dock_response(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self.get_logger().error(f'Box docker request failed. {error}')
            handle = None
        if handle is None or not handle.accepted:
            if self._cancel_requested:
                self._reset()
                self.get_logger().info('Docking canceled. Queued waypoints cleared.')
            else:
                self.get_logger().error(f'The box docker rejected the {self._docking} request.')
                self._next_docking_step(succeeded=False)
            return
        self._dock_handle = handle
        handle.get_result_async().add_done_callback(self._on_dock_result)
        if self._cancel_requested:
            handle.cancel_goal_async().add_done_callback(self._on_cancel_response)

    def _on_dock_result(self, future):
        self._dock_handle = None
        if self._cancel_requested:
            self._reset()
            self.get_logger().info('Docking stopped. Queued waypoints cleared.')
            return
        try:
            result = future.result()
            succeeded = result.status == GoalStatus.STATUS_SUCCEEDED and result.result.success
            code = result.result.error_code
        except Exception as error:
            self.get_logger().error(f'Box docker result request failed. {error}')
            succeeded, code = False, None
        if not succeeded and code is not None:
            self.get_logger().error(f'Box docker {self._docking} failed with error {code}. See the box_docker log.')
        self._next_docking_step(succeeded=succeeded)

    def _next_docking_step(self, *, succeeded):
        if self._docking == 'dock':
            if not succeeded:
                self.get_logger().error('Docking failed. Backing away from the box and returning home.')
                self._start_undock()
                return
            dwell = float(self.get_parameter('dock_dwell').value)
            self.get_logger().info(f'Docked. Backing out in {dwell:.0f} s.')
            self._docking = 'dwell'
            self._dwell_timer = self.create_timer(max(dwell, 0.01), self._on_dwell_done)
        else:
            if not succeeded:
                self.get_logger().warning('Backing out failed. Returning home from here.')
            self._finish_docking()

    def _on_dwell_done(self):
        self.destroy_timer(self._dwell_timer)
        self._dwell_timer = None
        if self._docking == 'dwell':
            self._start_undock()

    def _finish_docking(self):
        self._docking = None
        self.get_logger().info('Returning home.')
        self._send_next_goal()
        self._publish_markers()

    def _cancel_mission(self, _request, response):
        if not self._cancel_requested:
            self._pending.clear()
            if self._active is None and self._docking in (None, 'dwell'):
                self._reset()
            else:
                self._cancel_requested = True
                handle = self._goal_handle if self._active is not None else self._dock_handle
                if handle is not None:  # Otherwise the goal response cancels it.
                    handle.cancel_goal_async().add_done_callback(self._on_cancel_response)
                self._publish_markers()
        response.success = True
        response.message = (
            'Waiting for the active goal to finish canceling.'
            if self._cancel_requested else 'Route cleared.'
        )
        return response

    def _on_cancel_response(self, future):
        if not (self._cancel_requested or self._holding):
            return
        try:
            if not future.result().goals_canceling:
                self.get_logger().warning('Nav2 did not accept cancellation. Waiting for its result.')
        except Exception as error:
            self.get_logger().warning(f'Nav2 cancellation request failed. {error}')

    def _abort(self, reason):
        self._reset()
        self.get_logger().error(f'{reason} Route cleared.')

    def _reset(self, *, keep_markers=False):
        self._pending.clear()
        self._visited.clear()
        self._reversed_legs.clear()
        self._home = None
        self._active = None
        self._goal_handle = None
        self._turnaround = None
        self._returning = False
        self._cancel_requested = False
        self._holding = False
        self._docking = None
        self._dock_handle = None
        if self._dwell_timer is not None:
            self.destroy_timer(self._dwell_timer)
            self._dwell_timer = None
        if not keep_markers:
            self._publish_markers()

    def _publish_markers(self):
        # Publish the whole route so a late RViz subscriber can draw it in one update.
        clear = Marker()
        clear.header.frame_id = 'map'
        clear.id = -1
        clear.action = Marker.DELETEALL
        markers = MarkerArray(markers=[clear])

        points = list(self._visited)
        if self._returning:
            points.append(self._turnaround)
        else:
            if self._active is not None:
                points.append(self._active)
            points.extend(self._pending)

        stops = [] if self._home is None else [('Home', self._home, (0.10, 0.75, 0.20))]
        for number, waypoint in enumerate(points, 1):
            if waypoint is self._turnaround:
                stops.append(('Turnaround', waypoint, (1.0, 0.45, 0.0)))
            else:
                stops.append((str(number), waypoint, (0.0, 0.45, 1.0)))

        for index, (label, waypoint, color) in enumerate(stops):
            active = self._active is not None and (waypoint.x, waypoint.y) == (self._active.x, self._active.y)
            disc = self._marker('waypoints', index, waypoint, color)
            disc.type = Marker.CYLINDER
            disc.pose.position.z = 0.10
            disc.scale.x = disc.scale.y = 0.60 if active else 0.40
            disc.scale.z = 0.05
            text = self._marker('labels', index, waypoint, (0.85, 0.0, 0.0))
            text.type = Marker.TEXT_VIEW_FACING
            text.pose.position.y += 0.55  # Beside the disc, toward the top of the RViz view.
            text.pose.position.z = 0.30
            text.scale.z = 0.45
            text.text = label
            markers.markers.extend([disc, text])

        self._markers.publish(markers)

    @staticmethod
    def _marker(namespace, index, waypoint, color):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = namespace
        marker.id = index
        marker.action = Marker.ADD
        marker.pose.position.x = waypoint.x
        marker.pose.position.y = waypoint.y
        marker.pose.orientation.w = 1.0
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.0
        return marker


def main(args=None):
    rclpy.init(args=args)
    node = WaypointReturn()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
