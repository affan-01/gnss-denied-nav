# guidance/

Waypoint follower. FR-10.

**You write:** `waypoints.py`: `WaypointFollower` (acceptance-radius logic, cruise-speed
feed-forward velocity, heading to the next waypoint). Tests: `tests/test_waypoints.py`.

Scenario loading lives in `common/scenario.py` (already written). Output goes to `control/` as a
`Setpoint`. Gate-following guidance (FR-34) comes later and lives in `gates/`.
