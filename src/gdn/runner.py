"""The M1 flight loop: sensors -> nav state -> guidance -> control -> motors. Glue.

Phases:
  takeoff  climb at the start xy to the scenario altitude
  mission  "hover": hold for hover_duration.  "waypoints": fly the list.
  hold     (waypoints only) hover over the last waypoint briefly, then finish

`fly` takes the Webots `Robot` object so the logic stays in src/ and the controller file stays
a thin entry point.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from gdn.common.scenario import Scenario
from gdn.common.types import NavState, SensorFrame, Setpoint
from gdn.control.actuators import MavicMotors
from gdn.control.flight_controller import FlightController
from gdn.control.params import ControlGains
from gdn.guidance.waypoints import WaypointFollower
from gdn.sensors.webots_sensors import MavicSensors

TAKEOFF_ALTITUDE_TOL = 0.5  # m: takeoff is "done" within this of the target altitude
FINAL_HOLD_S = 3.0  # s of hovering after the last waypoint
LOG_EVERY_S = 1.0


def nav_state_from_gps(frame: SensorFrame) -> NavState:
    """The M1 nav source (FR-11): position and velocity straight from GPS."""
    if frame.gps_position is None or frame.gps_velocity is None:
        raise RuntimeError("GPS is unavailable; the estimator nav source arrives in M6+")
    return NavState(
        t=frame.t,
        position=frame.gps_position,
        velocity=frame.gps_velocity,
        rpy=frame.rpy,
        gyro=frame.gyro,
    )


def fly(robot: Any, scenario: Scenario) -> dict[str, Any]:
    """Run the scenario to completion. Returns a small summary dict."""
    if scenario.nav_source != "gps":
        raise NotImplementedError("only nav_source: gps is supported in M1")

    timestep = int(robot.getBasicTimeStep())
    dt = timestep / 1000.0
    sensors = MavicSensors(robot, timestep)
    motors = MavicMotors(robot)
    controller = FlightController(ControlGains.from_dict(scenario.control))
    follower = (
        WaypointFollower(
            scenario.waypoints,
            scenario.acceptance_radius,
            scenario.cruise_speed,
            initial_yaw=scenario.start_yaw,
        )
        if scenario.mode == "waypoints"
        else None
    )

    start_hold = np.array([*scenario.start_xy, scenario.altitude])
    phase = "takeoff"
    phase_start = 0.0
    next_log = 0.0
    outcome = "timeout"

    try:
        while robot.step(timestep) != -1:
            t = robot.getTime()
            state = nav_state_from_gps(sensors.read(t))

            if phase == "takeoff":
                setpoint = Setpoint(position=start_hold, yaw=scenario.start_yaw)
                if abs(state.position[2] - scenario.altitude) < TAKEOFF_ALTITUDE_TOL:
                    phase, phase_start = "mission", t
                    print(f"[{t:6.1f}s] takeoff complete, starting {scenario.mode}")
            elif phase == "mission" and follower is not None:
                setpoint = follower.update(state)
                if follower.done:
                    phase, phase_start = "hold", t
                    print(f"[{t:6.1f}s] final waypoint reached, holding")
            elif phase == "mission":  # hover mode
                setpoint = Setpoint(position=start_hold, yaw=scenario.start_yaw)
                if t - phase_start >= scenario.hover_duration:
                    outcome = "success"
                    break
            else:  # "hold" after the last waypoint
                assert follower is not None
                setpoint = follower.update(state)
                if t - phase_start >= FINAL_HOLD_S:
                    outcome = "success"
                    break

            motors.apply(controller.step(state, setpoint, dt))

            if t >= next_log:
                next_log = t + LOG_EVERY_S
                p, sp = state.position, setpoint.position
                print(
                    f"[{t:6.1f}s] {phase:8s} pos=({p[0]:6.1f},{p[1]:6.1f},{p[2]:5.1f}) "
                    f"target=({sp[0]:6.1f},{sp[1]:6.1f},{sp[2]:5.1f}) "
                    f"rpy_deg=({np.degrees(state.rpy[0]):5.1f},{np.degrees(state.rpy[1]):5.1f},"
                    f"{np.degrees(state.rpy[2]):6.1f})"
                )

            if t >= scenario.timeout:
                break
    finally:
        motors.stop()

    summary = {"scenario": scenario.name, "outcome": outcome, "sim_time": robot.getTime()}
    print(f"run finished: {summary}")
    return summary
