"""Waypoint follower. STUB: you implement it (tests/test_waypoints.py). FR-10."""

from __future__ import annotations

import numpy as np

from gdn.common.types import NavState, Setpoint


class WaypointFollower:
    """Walks through an ordered list of waypoints.

    Contract (covered by tests):
      * `update(state)` returns the Setpoint for the *current* waypoint and advances to the
        next one once the drone is within `acceptance_radius` (3-D distance).
      * Setpoint.position = the current waypoint.
      * Setpoint.velocity_ff = cruise_speed * unit vector from the drone toward the waypoint
        (feed-forward; the controller still closes the loop on position).
      * Setpoint.yaw = heading toward the waypoint (atan2 of the horizontal offset). Don't
        spin to a new heading when the waypoint is nearly overhead: keep the last yaw if the
        horizontal distance is tiny.
      * After the last waypoint is reached, `done` is True and update() keeps returning a
        hold setpoint at the final waypoint with zero feed-forward velocity.
    """

    def __init__(
        self,
        waypoints: np.ndarray,
        acceptance_radius: float,
        cruise_speed: float,
        initial_yaw: float = 0.0,
    ) -> None:
        self.waypoints = np.asarray(waypoints, dtype=float)
        self.acceptance_radius = acceptance_radius
        self.cruise_speed = cruise_speed
        self.index = 0
        self.last_yaw = initial_yaw

    @property
    def done(self) -> bool:
        """True once every waypoint has been reached."""
        raise NotImplementedError("TODO(M1): guidance/waypoints.py WaypointFollower.done")

    def update(self, state: NavState) -> Setpoint:
        """Advance if the current waypoint is reached, then return the setpoint to fly."""
        raise NotImplementedError("TODO(M1): guidance/waypoints.py WaypointFollower.update")
