from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from math import atan2, cos, floor, hypot, isfinite, sin

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    yaw: float | None = None


def yaw_from_quaternion(q):
    return atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointReturn(Node):
    def __init__(self):
        super().__init__('waypoint_return')
        self.declare_parameter('max_pose_age', 1.0)
        self.declare_parameter('waypoint_behavior_tree', '')
        self._map = None
        self._tf = Buffer(node=self)
        self._tf_listener = TransformListener(self._tf, self)
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._pending: deque[Waypoint] = deque()
        self._visited: list[Waypoint] = []
        self._home = None
        self._active = None
        self._goal_handle = None
        self._turnaround = None
        self._returning = False
        self._cancel_requested = False

        snapshot_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, snapshot_qos)
        self._markers = self.create_publisher(MarkerArray, '~/markers', snapshot_qos)
        self.create_subscription(PointStamped, '/clicked_point', self._on_waypoint, 10)
        self.create_subscription(PointStamped, '/turnaround_point', self._on_turnaround, 10)
        self.create_service(Trigger, '~/cancel', self._cancel_mission)
        self._publish_markers()
        self.get_logger().info('Waiting for a live map and RViz waypoint clicks.')

    def _on_map(self, msg):
        self._map = msg

    def _on_waypoint(self, msg):
        self._queue_click(msg, turnaround=False)

    def _on_turnaround(self, msg):
        self._queue_click(msg, turnaround=True)

    def _queue_click(self, msg, *, turnaround):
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

    def _robot_pose(self):
        tf = self._tf.lookup_transform('map', 'base_link', Time())
        clock = self.get_clock()
        stamp = Time.from_msg(tf.header.stamp, clock_type=clock.clock_type)
        age_seconds = (clock.now() - stamp).nanoseconds / 1e9
        if age_seconds > self.get_parameter('max_pose_age').value:
            raise ValueError(f'Robot pose is {age_seconds:.2f} seconds old.')
        translation = tf.transform.translation
        yaw = yaw_from_quaternion(tf.transform.rotation)
        return Waypoint(translation.x, translation.y, yaw)

    def _send_next_goal(self):
        if self._active is not None or not self._pending:
            return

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
            self.get_logger().info(f'Home recorded at ({robot.x:.2f}, {robot.y:.2f}).')

        dx, dy = waypoint.x - robot.x, waypoint.y - robot.y
        yaw = waypoint.yaw
        if yaw is None:
            yaw = atan2(dy, dx) if hypot(dx, dy) > 0.01 else robot.yaw
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = waypoint.x
        pose.pose.position.y = waypoint.y
        pose.pose.orientation.z = sin(yaw / 2.0)
        pose.pose.orientation.w = cos(yaw / 2.0)
        goal = NavigateToPose.Goal()
        goal.pose = pose
        if waypoint.yaw is None:
            goal.behavior_tree = self.get_parameter('waypoint_behavior_tree').value

        self._active = waypoint
        leg = 'Return' if self._returning else 'Outbound'
        self.get_logger().info(f'{leg} goal at ({waypoint.x:.2f}, {waypoint.y:.2f}).')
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
        if self._cancel_requested:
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
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            or result.result.error_code != NavigateToPose.Result.NONE
        ):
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
                self._reset()
                self.get_logger().info('Reached home.')
                return
        elif waypoint is self._turnaround:
            self._returning = True
            self._pending.extend(reversed(self._visited))
            self._pending.append(self._home)
            self.get_logger().info('Reached the turnaround point. Returning home.')
        else:
            self._visited.append(waypoint)

        self._send_next_goal()
        self._publish_markers()

    def _cancel_mission(self, _request, response):
        if not self._cancel_requested:
            self._pending.clear()
            if self._active is None:
                self._reset()
            else:
                self._cancel_requested = True
                if self._goal_handle is not None:
                    self._goal_handle.cancel_goal_async().add_done_callback(self._on_cancel_response)
                self._publish_markers()
        response.success = True
        response.message = (
            'Waiting for the active goal to finish canceling.'
            if self._cancel_requested else 'Route cleared.'
        )
        return response

    def _on_cancel_response(self, future):
        if not self._cancel_requested:
            return
        try:
            if not future.result().goals_canceling:
                self.get_logger().warning('Nav2 did not accept cancellation. Waiting for its result.')
        except Exception as error:
            self.get_logger().warning(f'Nav2 cancellation request failed. {error}')

    def _abort(self, reason):
        self._reset()
        self.get_logger().error(f'{reason} Route cleared.')

    def _reset(self):
        self._pending.clear()
        self._visited.clear()
        self._home = None
        self._active = None
        self._goal_handle = None
        self._turnaround = None
        self._returning = False
        self._cancel_requested = False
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

        for index, waypoint in enumerate(points):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.ns = 'waypoints'
            marker.id = index
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = waypoint.x
            marker.pose.position.y = waypoint.y
            marker.pose.position.z = 0.12
            marker.pose.orientation.w = 1.0
            diameter = 0.30 if waypoint is self._active else 0.22
            marker.scale.x = marker.scale.y = marker.scale.z = diameter
            marker.color.a = 1.0
            if waypoint is self._turnaround:
                marker.color.r, marker.color.g, marker.color.b = (1.0, 0.55, 0.05)
            else:
                marker.color.r, marker.color.g, marker.color.b = (0.10, 0.75, 1.0)
            markers.markers.append(marker)

        self._markers.publish(markers)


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
