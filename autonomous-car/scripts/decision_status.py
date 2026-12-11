"""Read-only account of the command and sensor evidence used by the controller."""
from drive_checks import sample_current

from mission_track import STOP_HOLD_X, TURN_DIRECTIONS

def motion_state(d):
    if d.pending:
        if d.bypass_blocked:
            if d.exit_code is None:
                return "braking", "Cannot bypass the obstacle. Braking", d.stop_reason
            title = ("Cannot bypass the obstacle. Standstill confirmed"
                     if d.final_stationary else "Cannot bypass the obstacle. Standstill unconfirmed")
            return "done" if d.exit_code == 0 else "failed", title, d.stop_reason
        if d.exit_code is not None:
            title = "Run completed" if d.exit_code == 0 else "Run aborted"
            return ("done" if d.exit_code == 0 else "failed", title, d.stop_reason)
        return "braking", "Braking", d.stop_reason
    if d.started is None:
        if d.last_camera_stamp is not None and not d.camera_warm_ready:
            return "waiting", "Warming up the camera", f"Waiting for three consecutive fresh frames: {d.camera_warm_hits}/3. The drive command stays at zero."
        return "waiting", "Waiting for startup data", "Fresh sensor data and a drive connection are required to start."
    if d.sensor_wait_since is not None:
        names = {"image": "camera", "scan": "lidar", "gps": "GPS", "odom": "odometry", "clock": "simulation clock"}
        return "sensor_wait", "Waiting for fresh data", "Drive command is zero. Waiting for: " + ", ".join(names[k] for k in d.missing_inputs)
    if d.holding:
        if d.still_since is None:
            return "stop_brake", "Braking at the STOP sign", "STOP sign confirmed. Waiting for odometry to confirm standstill."
        return "stop_hold", "Stopped at the STOP sign", "Drive command is zero. Counting three seconds at standstill."
    if d.mission_bypass or d.branch_bypass:
        along = d.gps_xy[0]
        bypass = d.mission_bypass
        if d.branch_bypass:
            along = TURN_DIRECTIONS[d.turn_direction] * d.gps_xy[1]
            bypass = d.branch_bypass
        _, passing, returning, end = bypass
        if end is not None and along >= returning:
            return "return_lane", "Returning to the right lane", "Reached the return point on the planned bypass path."
        if along >= passing:
            return "passing", "Passing the obstacle", "Continuing in the clear lane."
        return "detour", "Starting a left-side bypass", "Lidar shows a clear adjacent lane. No solid centerline has been confirmed."
    if d.scenario == "obstacle" and d.detouring:
        if d.goal >= 2:
            return "return_route", "Returning to the route", "Reached the final bypass waypoint."
        return "detour", "Passing on the " + ("left" if d.detour_side == 1 else "right"), "No obstacles detected in the selected passing corridor."
    if d.scenario == "mission" and d.goal == 1:
        return "turn", "Turning " + ("left" if d.turn_direction == "left" else "right"), "Reached the junction. Taking the turn selected by the operator."
    if d.stop_confirmed and not d.stop_completed and d.scenario == "mission":
        return "approach_stop", "Approaching the STOP sign", f"Camera confirmed the sign. Braking begins at x = {STOP_HOLD_X:g} m."
    if d.scenario == "mission" and d.goal == len(d.waypoints)-1:
        return "exit_lane", "Following the branch", "Turn complete. Checking for obstacles ahead."
    return "track", "Following the route", "The controller is driving to the next waypoint."


def snapshot(d, now, state):
    required = {"odom", "scan"}
    if d.use_stop or d.scenario == "marking":
        required.add("image")
    if d.use_gps:
        required.add("gps")
    sensors = {}
    for name in ("image", "scan", "gps", "odom"):
        if name not in d.stamps:
            flag = "no data"
        elif name == "scan" and d.scan is None or name == "odom" and name not in d.arrivals:
            flag = "error"
        elif name == "image" and d.started is None and not d.camera_warm_ready:
            flag = "warming up"
        elif d.clock_s is None or now - d.clock_wall >= 2.5:
            flag = "no timestamp"
        elif not sample_current(d.stamps, d.arrivals, [name], d.clock_s, now):
            flag = "stale"
        else:
            flag = "fresh"
        sensors[name] = {"status": flag, "required": name in required}
    ahead = min((a for a,b in d.scan or () if a > 0 and abs(b)<0.8), default=None)
    hold = None
    if d.holding and d.still_since is not None:
        hold = max(0, 3 - (d.stamps["odom"] - d.still_since))
    decision_kind = "status"
    if d.bypass_blocked:
        decision_kind = "blocked"
    elif d.pending and (d.pending[0] != 0 or d.exit_code not in (None, 0)):
        decision_kind = "fault"
    return dict(decision_kind=decision_kind, state=state[0], title=state[1], reason=state[2], scenario=d.scenario,
                turn=d.turn_direction if d.scenario=="mission" else None,
                sim_s=d.clock_s, elapsed_s=(max(0,d.clock_s-d.started_sim) if d.started_sim is not None and d.clock_s is not None else None),
                command_v=d.last_command[0], command_w=d.last_command[1],
                measured_v=d.odom.twist.twist.linear.x if d.odom else None,
                stop_hits=d.stop_hits, stop_confirmed=d.stop_confirmed, stop_completed=d.stop_completed,
                stop_enabled=d.use_stop, remaining_s=hold,
                marking=d.marking if d.scenario in ("marking", "mission") else None,
                lane_check=d.lane_check, front_m=ahead, valid_scan=d.scan is not None,
                sensors=sensors, clock_ok=d.clock_wall is not None and now-d.clock_wall<2.5,
                stationary=d.final_stationary, outcome=d.exit_code)
