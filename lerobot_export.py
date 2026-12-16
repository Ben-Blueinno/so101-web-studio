"""Generate a self-contained SO-101 route function for existing LeRobot projects."""
from textwrap import dedent, indent

from program_editor import compile_program


# This source is included in the exported file, so it can be dropped into an existing project.
RUNNER = dedent('''
    def run_route(robot: SO101Follower, *, joint_directions=None, approve=None):
        """Run the route on a connected, calibrated SO-101 using use_degrees=True.

        joint_directions overrides the exported model-to-motor signs, keyed by
        joint name. If supplied, approve(step_number, action) must return true
        before that step moves. The caller owns the robot connection.
        """
        if not robot.is_connected or not robot.is_calibrated:
            raise ValueError("Connect and calibrate the SO-101 before running the route.")
        if not robot.config.use_degrees:
            raise ValueError("Configure your SO101Follower with use_degrees=True.")
        if ARM_CONFIG["arms"].get(_ARM_LABEL):
            verify_arm_config(robot)
        directions = {**_EXPORTED_DIRECTIONS, **(joint_directions or {})}
        start = robot.get_observation()
        def resolve_target(joint, field, value):
            direction = directions.get(joint)
            if type(direction) is not int or direction not in (-1, 1):
                raise ValueError(f"Set the verified sign for {joint} to 1 or -1.")
            key = f"{joint}.pos"
            calibration = robot.calibration[joint]
            span = calibration.range_max - calibration.range_min
            if span <= 0:
                raise ValueError(f"{joint}: invalid saved calibration range.")
            origin = float(start[key])
            if joint == "gripper":
                low, high = 0.0, 100.0
                target = value if direction == 1 else 100 - value
                tolerance = max(0.5, 110 / span)
            else:
                # The SO-101 STS3215 encoder uses 4096 positions per turn.
                limit = span * 180 / 4095
                low, high = -limit, limit
                target = direction * value
                if field == "offset_deg":
                    target += origin
                tolerance = 0.5
            if not (isfinite(origin) and low - tolerance <= origin <= high + tolerance
                    and low <= target <= high):
                raise ValueError(f"{joint}: start or target is outside the calibrated range.")
            return key, target, low, high, tolerance

        targets = [[resolve_target(*action) for action in group] for group in _ROUTE]

        expected = {key: float(start[key]) for key in robot.action_features if key.endswith(".pos")}

        for index, group in enumerate(targets, 1):
            goals = {key: target for key, target, _, _, _ in group}
            if approve is not None and not approve(index, goals.copy()):
                return robot.get_observation()
            observed = robot.get_observation()
            for axis, previous in expected.items():
                drift_tolerance = 3 if axis == "gripper.pos" else 2
                if not abs(float(observed[axis]) - previous) <= drift_tolerance:
                    raise RuntimeError(f"{axis}: arm moved away from the expected pose before step {index}.")
            step_start = {key: float(observed[key]) for key in goals}
            started = monotonic()
            best_error = {key: abs(target - step_start[key]) for key, target in goals.items()}
            duration = max(2.0, max(best_error.values()) / 5)
            last_progress = dict.fromkeys(goals, started)
            while True:
                observed = robot.get_observation()
                now = monotonic()
                progress = min(1, (now - started) / duration)
                commands = {}
                reached = True
                for key, target, low, high, tolerance in group:
                    current = float(observed[key])
                    if not low - tolerance <= current <= high + tolerance:
                        raise RuntimeError(f"{key}: measured value is outside the calibrated range.")
                    error = abs(target - current)
                    if error <= tolerance or best_error[key] - error >= 0.1:
                        last_progress[key], best_error[key] = now, error
                    if error <= tolerance:
                        continue
                    reached = False
                    if now - last_progress[key] >= 3 or now - started >= duration * 4 + 3:
                        raise RuntimeError(f"{key}: did not reach {target:.2f} at step {index}.")
                    planned = step_start[key] + (target - step_start[key]) * progress
                    if (planned - current) * (target - current) > 0:
                        increment = min(1.0, abs(planned - current), error)
                        commands[key] = min(high, max(low, current + copysign(increment, target - current)))
                if reached:
                    break
                if commands:
                    robot.send_action(commands)
                sleep(0.05)
            expected.update(goals)

        return robot.get_observation()
''').lstrip()


SETUP = dedent('''
    def _arm_settings(robot, arm):
        if not robot.is_connected:
            raise ValueError("Connect the follower first.")
        config = ARM_CONFIG["arms"].get(arm)
        if not config:
            raise ValueError("No verified arm configuration was exported. Read and save settings in Studio first.")
        actual = robot.bus.read_calibration()
        for joint, expected in config["calibration"].items():
            if joint not in actual or any(getattr(actual[joint], field, None) != value for field, value in expected.items()):
                raise ValueError(f"{joint}: connected arm calibration differs from the exported configuration.")
            if robot.bus.motors[joint].model != "sts3215" or robot.bus.read("Operating_Mode", joint) != 0:
                raise ValueError(f"{joint}: expected STS3215 in position mode.")
        return config

    def configure_arm(robot, *, arm=_ARM_LABEL):
        """Explicit runtime setup using LeRobot; no motion, torque-enable or EEPROM writes.

        Support the arm and disable motor torque before calling. Call after
        robot.connect(), which may overwrite gains with its own defaults.
        This function leaves torque off. Do not enable it until the path is clear.
        """
        config = _arm_settings(robot, arm)
        for joint in config["motors"]:
            if robot.bus.read("Torque_Enable", joint) != 0:
                raise ValueError("All torques must be off before configuring.")
        # LeRobot disable_torque() also unlocks EEPROM. Relock first so these
        # explicit setup writes remain runtime-only and cannot persist accidentally.
        for joint in config["motors"]:
            if robot.bus.read("Lock", joint) != 1:
                robot.bus.write("Lock", joint, 1)
                if robot.bus.read("Lock", joint) != 1:
                    raise ValueError(f"{joint}: could not lock EEPROM before runtime setup.")
        fields = (("Max_Torque_Limit", "power_on_cap"), ("Torque_Limit", "active_cap"),
                  ("P_Coefficient", "p"), ("D_Coefficient", "d"), ("I_Coefficient", "i"))
        previous = {joint: {reg: robot.bus.read(reg, joint) for reg, _ in fields} for joint in config["motors"]}

        def write(reg, joint, value):
            if any(robot.bus.read("Torque_Enable", name) != 0 or robot.bus.read("Lock", name) != 1 for name in config["motors"]):
                raise ValueError("Torque/EEPROM state changed during configuration.")
            robot.bus.write(reg, joint, value)
            if robot.bus.read(reg, joint) != value:
                raise ValueError(f"{joint}: {reg} failed readback.")

        try:
            for joint in config["motors"]:
                write("I_Coefficient", joint, 0)
            for reg, field in fields:
                for joint, motor in config["motors"].items():
                    write(reg, joint, motor[field])
        except Exception as error:
            try:
                for joint in previous:
                    write("I_Coefficient", joint, 0)
                for reg, _ in fields:
                    for joint in previous:
                        write(reg, joint, previous[joint][reg])
            except Exception as restore_error:
                raise RuntimeError("Tuning failed and restore could not be verified. Keep torque off and inspect settings.") from restore_error
            raise RuntimeError("Tuning failed; original runtime settings restored, torque remains off.") from error
        return config

    def verify_arm_config(robot, *, arm=_ARM_LABEL):
        """Read-only comparison before deployment; never applies settings."""
        config = _arm_settings(robot, arm)
        for reg, field in (("Max_Torque_Limit", "power_on_cap"), ("Torque_Limit", "active_cap"),
                           ("P_Coefficient", "p"), ("D_Coefficient", "d"), ("I_Coefficient", "i")):
            for joint, motor in config["motors"].items():
                if robot.bus.read(reg, joint) != motor[field]:
                    raise ValueError(f"{joint}: {reg} differs from exported settings. Support arm and run configure_arm with torque off.")
''').lstrip()


def validate_configs(configs):
    names = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
    for label, config in configs.items():
        if label not in ("A", "B") or not isinstance(config, dict) or type(config.get("schema_version")) is not int or config.get("schema_version") != 1 or config.get("robot_model") != "so101_follower":
            raise ValueError("Invalid exported arm configuration.")
        if not isinstance(config.get("motors"), dict) or not isinstance(config.get("calibration"), dict) or set(config["motors"]) != set(names) or set(config["calibration"]) != set(names):
            raise ValueError("Configuration needs all six calibrated motors.")
        for index, joint in enumerate(names, 1):
            motor, cal = config["motors"][joint], config["calibration"][joint]
            if not isinstance(motor, dict) or any(type(motor.get(k)) is not int or not 0 <= motor[k] <= 254 for k in ("p", "i", "d")) or any(type(motor.get(k)) is not int or not 0 <= motor[k] <= 1000 for k in ("power_on_cap", "active_cap")) or motor["active_cap"] > motor["power_on_cap"]:
                raise ValueError(f"{joint}: invalid gain or output cap.")
            if not isinstance(cal, dict) or type(cal.get("id")) is not int or cal.get("id") != index or type(cal.get("drive_mode")) is not int or cal.get("drive_mode") not in (0, 1) or any(type(cal.get(k)) is not int for k in ("homing_offset", "range_min", "range_max")) or abs(cal["homing_offset"]) > 2047 or not 0 <= cal["range_min"] < cal["range_max"] <= 4095:
                raise ValueError(f"{joint}: invalid calibration identity.")
        if "directions" in config and (not isinstance(config["directions"], dict) or any(type(config["directions"].get(j)) is not int or config["directions"][j] not in (-1, 1) for j in names)):
            raise ValueError("Invalid configuration directions.")
        if "rest_raw" in config and (not isinstance(config["rest_raw"], dict) or any(type(config["rest_raw"].get(j)) is not int or not config["calibration"][j]["range_min"] <= config["rest_raw"][j] <= config["calibration"][j]["range_max"] for j in names)):
            raise ValueError("Invalid configuration rest pose.")
        metadata = config.get("verification")
        if metadata is not None:
            import json
            import math
            if not isinstance(metadata, dict) or len(json.dumps(metadata, allow_nan=False, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) > 8000000:
                raise ValueError("Invalid or oversized verification metadata.")
            if "name" in metadata and (not isinstance(metadata["name"], str) or len(metadata["name"]) > 80):
                raise ValueError("Invalid physical arm name.")
            settings = metadata.get("settings")
            if "settings" in metadata:
                if not isinstance(settings, dict) or type(settings.get("schema_version")) is not int or settings.get("schema_version") != 1 or not isinstance(settings.get("joints"), list) or not settings.get("joints") or any(not isinstance(j, str) for j in settings["joints"]) or len(set(settings["joints"])) != len(settings["joints"]) or any(j not in names for j in settings["joints"]):
                    raise ValueError("Invalid verification joints.")
                for key, low, high in (("amplitude", .1, 10), ("tolerance", .1, 5), ("hold_ms", 500, 5000), ("step_size", .1, 5), ("endpoint_inset", 0, 10)):
                    value = settings.get(key)
                    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high or (key == "hold_ms" and value != int(value)):
                        raise ValueError("Invalid verification criteria.")
                if not isinstance(settings.get("limits"), dict):
                    raise ValueError("Invalid verification limits.")
                for joint in settings["joints"]:
                    bounds = settings.get("limits", {}).get(joint)
                    if not isinstance(bounds, list) or len(bounds) != 2 or any(type(v) not in (int, float) or not math.isfinite(v) for v in bounds) or bounds[0] >= bounds[1]:
                        raise ValueError("Invalid verification limits.")
            def inspect(node, depth=0):
                if depth > 30:
                    raise ValueError("Nested verification report.")
                if isinstance(node, dict):
                    for key, child in node.items():
                        if key == "verification":
                            raise ValueError("Nested verification report.")
                        inspect(child, depth + 1)
                elif isinstance(node, list):
                    for child in node:
                        inspect(child, depth + 1)
            inspect(metadata)
            if "report" in metadata:
                validate_verification_report(metadata["report"])
    return configs


def validate_verification_report(report):
    """Version 1 historical evidence contract; mirrored by arm-config.js.

    Compare report-internal identities, never require the current outer rest or
    tuning to match this historical configuration.
    """
    import math
    import json
    names = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
    def fail():
        raise ValueError("Invalid verification report evidence or identity.")
    def finite(value):
        return type(value) in (int, float) and math.isfinite(value)
    def integer(value):
        return type(value) is int
    if not isinstance(report, dict) or type(report.get("schema_version")) is not int or report.get("schema_version") != 1 or report.get("algorithm_version") != "first-use-v1" or report.get("outcome") not in ("completed", "failed", "stopped") or type(report.get("at_rest")) is not bool:
        fail()
    start, end = report.get("started_at"), report.get("ended_at")
    if not finite(start) or not finite(end) or start < 0 or end < start:
        fail()
    config = report.get("configuration")
    if not isinstance(config, dict):
        fail()
    validate_configs({"A": config})
    if not isinstance(config.get("rest_raw"), dict) or not isinstance(config.get("directions"), dict):
        fail()
    settings, plan, steps = report.get("settings"), report.get("plan"), report.get("steps")
    if not isinstance(settings, dict) or not isinstance(plan, dict):
        fail()
    # Reuse exactly the settings contract without carrying any report history.
    validate_configs({"A": {**config, "verification": {"settings": settings}}})
    if type(plan.get("schema_version")) is not int or plan.get("schema_version") != 1 or plan.get("settings") != settings or plan.get("limits") != settings.get("limits") or not isinstance(plan.get("steps"), list) or not 1 <= len(plan["steps"]) <= 2048 or not integer(plan.get("total_count")) or plan["total_count"] != len(plan["steps"]) or not isinstance(steps, list) or len(steps) > plan["total_count"] or not integer(report.get("unrun_count")) or report["unrun_count"] != plan["total_count"] - len(steps):
        fail()
    def geometry(joint):
        cal = config["calibration"][joint]
        return (100 / (cal["range_max"] - cal["range_min"]), cal["range_min"]) if joint == "gripper" else (360 / 4095, (cal["range_min"] + cal["range_max"]) / 2)
    if "range_fault" in report:
        fault = report["range_fault"]
        if not isinstance(fault, dict) or fault.get("joint") not in names:
            fail()
        cal = config["calibration"][fault["joint"]]
        raw = fault.get("raw")
        if (
            fault.get("code") != "JOINT_OUT_OF_RANGE"
            or fault.get("label") not in ("A", "B")
            or fault.get("source") not in ("current", "saved_rest", "target", "reference")
            or not integer(raw)
            or not all(integer(fault.get(k)) for k in ("minimum_raw", "maximum_raw"))
            or abs(raw) > 9007199254740991
            or fault.get("minimum_raw") != cal["range_min"]
            or fault.get("maximum_raw") != cal["range_max"]
            or cal["range_min"] <= raw <= cal["range_max"]
            or report["outcome"] == "completed"
            or (fault["source"] == "current" and not 0 <= raw <= 4095)
            or not all(finite(fault.get(k)) for k in ("actual", "minimum", "maximum"))
            or fault.get("unit") != ("%" if fault["joint"] == "gripper" else "°")
        ):
            fail()
        scale, origin = geometry(fault["joint"])
        if any(abs(value - (ticks - origin) * scale) > 1e-6 for value, ticks in ((fault["actual"], raw), (fault["minimum"], cal["range_min"]), (fault["maximum"], cal["range_max"]))):
            fail()
    def pose(value):
        return isinstance(value, dict) and all(integer(value.get(j)) and 0 <= value[j] <= 65535 for j in names)
    if not pose(config["rest_raw"]) or any(type(config["directions"].get(j)) is not int or config["directions"][j] not in (-1, 1) for j in names):
        fail()
    for joint in settings["joints"]:
        scale, origin = geometry(joint)
        low, high = settings["limits"][joint]
        cal = config["calibration"][joint]
        if low < (cal["range_min"] - origin) * scale or high > (cal["range_max"] - origin) * scale or not low <= (config["rest_raw"][joint] - origin) * scale <= high:
            fail()
    expected_steps = []
    excursion = 0
    for joint in settings["joints"]:
        scale, origin = geometry(joint)
        rest = config["rest_raw"][joint]
        low, high = settings["limits"][joint]
        rest_units = (rest - origin) * scale
        minimum, maximum = math.ceil(origin + low / scale - 1e-9), math.floor(origin + high / scale + 1e-9)
        # Match JavaScript Math.round (encoder coordinates are nonnegative).
        def bounded(value):
            return max(minimum, min(maximum, math.floor(origin + value / scale + .5)))
        lower, upper = min(rest_units, low + settings["endpoint_inset"]), max(rest_units, high - settings["endpoint_inset"])
        endpoints = [bounded(lower), bounded(upper)]
        small = [bounded(max(lower, rest_units - settings["amplitude"])), bounded(min(upper, rest_units + settings["amplitude"]))]
        seen = {rest}
        max_ticks = math.floor(settings["step_size"] / scale + 1e-9)
        if max_ticks < 1:
            fail()
        for target in small + [math.floor((rest + raw) / 2 + .5) for raw in endpoints] + endpoints:
            if target in seen:
                continue
            seen.add(target)
            identity = excursion
            excursion += 1
            for begin, end_raw, phase in ((rest, target, "excursion"), (target, rest, "return")):
                raw = begin
                while raw != end_raw:
                    raw += (1 if end_raw > raw else -1) * min(max_ticks, abs(end_raw - raw))
                    expected_steps.append(dict(joint=joint, raw_target=raw, target=(raw - origin) * scale, phase=phase, excursion_id=identity, return_boundary=phase == "return" and raw == rest))
                    if len(expected_steps) > 2048:
                        fail()
    # Permit only floating-point rounding noise in the unit conversion.
    if len(expected_steps) != len(plan["steps"]):
        fail()
    for actual, expected in zip(plan["steps"], expected_steps):
        if not isinstance(actual, dict) or set(actual) != set(expected) or any(actual[k] != v for k, v in expected.items() if k != "target") or not finite(actual.get("target")) or abs(actual["target"] - expected["target"]) > 1e-8:
            fail()
    previous = dict(config["rest_raw"])
    for step in plan["steps"]:
        if not isinstance(step, dict) or step.get("joint") not in settings["joints"] or not integer(step.get("raw_target")) or not finite(step.get("target")) or step.get("phase") not in ("excursion", "return") or not integer(step.get("excursion_id")) or step["excursion_id"] < 0 or type(step.get("return_boundary")) is not bool:
            fail()
        joint = step["joint"]
        scale, origin = geometry(joint)
        low, high = settings["limits"][joint]
        if abs(step["target"] - (step["raw_target"] - origin) * scale) > 1e-8 or not low - 1e-8 <= step["target"] <= high + 1e-8 or abs(step["raw_target"] - previous[joint]) * scale > settings["step_size"] + 1e-8 or step["return_boundary"] != (step["phase"] == "return" and step["raw_target"] == config["rest_raw"][joint]):
            fail()
        previous[joint] = step["raw_target"]
    def snapshot(value):
        if not isinstance(value, dict) or not isinstance(value.get("motion_goals"), dict) or not isinstance(value.get("motion_trace"), list) or len(value["motion_trace"]) > 256:
            fail()
        for flag in ("holding", "hold_unverified", "at_rest"):
            if flag in value and type(value[flag]) is not bool:
                fail()
        def raw_map(values):
            return isinstance(values, dict) and all(j in names and integer(v) and 0 <= v <= 4095 for j, v in values.items())
        def goals(values):
            return isinstance(values, dict) and all(j in names and isinstance(v, dict) and integer(v.get("commanded_raw")) and integer(v.get("readback_raw")) and 0 <= v["commanded_raw"] <= 4095 and 0 <= v["readback_raw"] <= 65535 for j, v in values.items())
        def diagnostics(values):
            return isinstance(values, dict) and all(j in names and isinstance(v, dict) and all(finite(x) for x in v.values()) for j, v in values.items())
        if not goals(value["motion_goals"]) or ("feedback" in value and not diagnostics(value["feedback"])):
            fail()
        for trace in value["motion_trace"]:
            if not isinstance(trace, dict) or not finite(trace.get("elapsed_ms")) or trace["elapsed_ms"] < 0 or not pose(trace.get("actual_raw")) or not raw_map(trace.get("targets_raw")) or not goals(trace.get("goals")) or not isinstance(trace.get("errors"), dict) or not all(j in names and finite(e) and e >= 0 for j, e in trace["errors"].items()) or not diagnostics(trace.get("feedback")):
                fail()
    failed = None
    for index, step in enumerate(steps):
        planned = plan["steps"][index]
        partial = isinstance(step, dict) and step.get("measurement_source") == "incomplete_scan"
        measured_joints = names
        if partial:
            failure = step.get("snapshot", {}).get("motion_failure") if isinstance(step.get("snapshot"), dict) else None
            raw = step.get("measured_raw")
            if (step.get("outcome") != "failed" or not isinstance(failure, dict) or
                    failure.get("measurement_source") != "incomplete_scan" or not isinstance(raw, dict) or
                    raw != failure.get("actual_raw") or not isinstance(step.get("errors"), dict) or
                    raw.keys() != step["errors"].keys() or not isinstance(failure.get("feedback"), dict)):
                fail()
            for joint, value in raw.items():
                packet = failure["feedback"].get(joint)
                if joint not in names or not integer(value) or not 0 <= value <= 65535 or not isinstance(packet, dict) or packet.get("position_raw") != value:
                    fail()
            measured_joints = raw.keys()
        if not isinstance(step, dict) or not integer(step.get("index")) or step["index"] != index or any(type(step.get(k)) is not type(v) or step.get(k) != v for k, v in planned.items()) or step.get("outcome") not in ("completed", "failed") or not pose(step.get("expected_raw")) or (not partial and not pose(step.get("measured_raw"))) or not isinstance(step.get("errors"), dict) or not all(finite(step["errors"].get(j)) and step["errors"][j] >= 0 for j in measured_joints) or not finite(step.get("started_at")) or not finite(step.get("ended_at")) or not start <= step["started_at"] <= step["ended_at"] <= end or not isinstance(step.get("snapshot"), dict):
            fail()
        for joint in measured_joints:
            target = step["raw_target"] if joint == step["joint"] else config["rest_raw"][joint]
            error = abs(step["measured_raw"][joint] - target) * geometry(joint)[0]
            if abs(step["errors"][joint] - error) > 1e-8 or (step["outcome"] == "completed" and error > settings["tolerance"] + 1e-8):
                fail()
        snapshot(step["snapshot"])
        goals = step["snapshot"].get("motion_goals")
        if not isinstance(goals, dict) or not isinstance(step["snapshot"].get("motion_trace"), list):
            fail()
        for joint, goal in goals.items():
            if joint not in names or not isinstance(goal, dict) or not integer(goal.get("commanded_raw")) or not integer(goal.get("readback_raw")) or (joint == step["joint"] and goal["commanded_raw"] != step["raw_target"]):
                fail()
        if step["outcome"] == "completed" and (step["joint"] not in goals or goals[step["joint"]]["readback_raw"] != step["raw_target"]):
            fail()
        if step["outcome"] != "completed":
            if failed is not None or index != len(steps) - 1 or not isinstance(step.get("error"), str):
                fail()
            failed = index
    for field, evidence, measured in (("bench_usable_limits_raw", expected_steps, False),
                                      ("physically_verified_limits_raw", steps, True)):
        if field not in report:
            continue
        bounds = {}
        for step in evidence:
            if measured and (step["outcome"] != "completed" or step["phase"] != "excursion"):
                continue
            joint = step["joint"]
            raw = step["measured_raw"][joint] if measured else step["raw_target"]
            lo, hi = bounds.get(joint, (config["rest_raw"][joint],) * 2)
            bounds[joint] = [min(lo, raw), max(hi, raw)]
        if report[field] != bounds:
            fail()
        for joint, values in report[field].items():
            cal = config["calibration"][joint]
            if not all(integer(v) and cal["range_min"] <= v <= cal["range_max"] for v in values):
                fail()
    if "failed_step" not in report or "final_pose" not in report or report.get("failed_step") != failed or (failed is not None and not integer(report.get("failed_step"))):
        fail()
    if report.get("final_pose") is None:
        if report["at_rest"] or report["outcome"] == "completed" or not isinstance(report.get("final_read_error"), str):
            fail()
    else:
        if not pose(report["final_pose"]) or not isinstance(report.get("final_snapshot"), dict):
            fail()
        snapshot(report["final_snapshot"])
        at_rest = all(abs(report["final_pose"][j] - config["rest_raw"][j]) * geometry(j)[0] <= settings["tolerance"] for j in names)
        if report["at_rest"] != at_rest:
            fail()
    if report["outcome"] == "completed" and (failed is not None or report["unrun_count"] != 0 or not report["at_rest"]):
        fail()
    if report["outcome"] == "failed" and not isinstance(report.get("error"), str):
        fail()
    if "configuration_fingerprint" in report:
        try:
            identity = json.loads(report["configuration_fingerprint"])
        except (TypeError, ValueError):
            fail()
        if not isinstance(identity, dict) or any(identity.get(k) != config[k] for k in ("calibration", "motors", "rest_raw", "directions")):
            fail()
    return report


def export_lerobot(source, directions, arm_configs=None):
    arm_configs = validate_configs(arm_configs or {})
    route = compile_program(source)
    actions = [action for step in route["steps"] for action in step.get("actions", [step])]
    followers = {action["follower"] for action in actions if "follower" in action}
    if len(followers) > 1:
        raise ValueError("Generate a LeRobot function for one arm at a time. Download Python source for a two-arm route.")
    arm_label = next(iter(followers), "A")
    for action in actions:
        action.pop("follower", None)
    groups = [tuple((action["joint"], key, value)
                    for action in step.get("actions", [step])
                    for key, value in action.items() if key != "joint")
              for step in route["steps"]]
    joints = dict.fromkeys(joint for group in groups for joint, _, _ in group)
    if route.get("coordinates") == "lerobot":
        signs = dict.fromkeys(joints, 1)
    else:
        signs = {joint: directions[joint] for joint in joints if joint in directions}
    entries = indent("".join(f"{group!r},\n" for group in groups), "    ")
    return (
        '"""Generated SO-101 route. Import run_route and pass your existing follower."""\n\n'
        "from math import copysign, isfinite\n"
        "from time import monotonic, sleep\n\n"
        "from lerobot.robots.so_follower import SO101Follower\n\n\n"
        f"_ROUTE = (\n{entries})\n"
        f"_EXPORTED_DIRECTIONS = {signs!r}\n"
        f"_ARM_LABEL = {arm_label!r}\n"
        f"ARM_CONFIG = {dict(schema_version=1, arms=arm_configs)!r}\n\n"
        + SETUP + "\n\n" + RUNNER
    )
