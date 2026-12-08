"""ROS-free checks the waypoint coordinator makes before it moves the robot. Times are in seconds."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, sin


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


class LocalizationGate:
    """Tracks map → base_link health.

    A loss during a route stops motion until an operator confirms, even after TF recovers, because the
    robot may have been moved or the map may have shifted. Without a route there is nothing to resume.
    """

    def __init__(self, healthy_time: float = 1.0):
        self.healthy_time = healthy_time
        self.healthy = False
        self.awaiting_confirmation = False
        self._healthy_since = None

    @property
    def may_move(self) -> bool:
        return self.healthy and not self.awaiting_confirmation

    def update(self, now: float, stamp: float | None, route_active: bool) -> str | None:
        """Feeds one TF check. stamp is None for a missing or stale transform.

        Returns 'lost', 'recovered' (motion still needs confirmation), 'ready' or None.
        """
        if stamp is None:
            self._healthy_since = None
            if not self.healthy:
                return None
            self.healthy = False
            if route_active:
                self.awaiting_confirmation = True
            return 'lost'
        if self.healthy:
            return None
        if self._healthy_since is None:
            self._healthy_since = now
            return None
        # Require fresh data for a while, published after the recovery started.
        if stamp > self._healthy_since and now - self._healthy_since >= self.healthy_time:
            self.healthy = True
            return 'recovered' if self.awaiting_confirmation else 'ready'
        return None

    def confirm(self) -> tuple[bool, str]:
        if not self.healthy:
            return False, 'Localization has not recovered. Nothing was resumed.'
        if not self.awaiting_confirmation:
            return True, 'No interrupted route to resume.'
        self.awaiting_confirmation = False
        return True, 'Resuming the route.'

    def clear(self):
        """Forgets an interrupted route, after it is canceled or cleared."""
        self.awaiting_confirmation = False

    def restart(self):
        """Treats localization as lost, for example after an ICP reset, and waits for fresh data again."""
        self.healthy = False
        self._healthy_since = None


class SettleDetector:
    """Reports when the robot has stopped moving after a goal, so the next leg starts from rest.

    Uses odom → base_link, which does not jump with map corrections.
    """

    def __init__(self, still_time: float = 0.6, max_wait: float = 4.0,
                 linear_tolerance: float = 0.01, angular_tolerance: float = 0.02):
        self.still_time = still_time
        self.max_wait = max_wait
        self.linear_tolerance = linear_tolerance
        self.angular_tolerance = angular_tolerance
        self.active = False
        self._started = 0.0
        self._anchor = None
        self._anchor_time = 0.0

    def start(self, now: float):
        self.active = True
        self._started = now
        self._anchor = None

    def cancel(self):
        self.active = False

    def update(self, now: float, pose: Pose | None) -> str | None:
        """Returns 'settled', 'timeout' or None while waiting."""
        if not self.active:
            return None
        if now - self._started >= self.max_wait:
            self.active = False
            return 'timeout'
        if pose is None:
            return None
        anchor = self._anchor
        if anchor is None or (
            hypot(pose.x - anchor.x, pose.y - anchor.y) > self.linear_tolerance or
            abs(atan2(sin(pose.yaw - anchor.yaw), cos(pose.yaw - anchor.yaw))) > self.angular_tolerance
        ):
            self._anchor = pose
            self._anchor_time = now
            return None
        if now - self._anchor_time >= self.still_time:
            self.active = False
            return 'settled'
        return None
