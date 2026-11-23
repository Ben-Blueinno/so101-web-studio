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
        if label not in ("A", "B") or config.get("schema_version") != 1 or config.get("robot_model") != "so101_follower":
            raise ValueError("Invalid exported arm configuration.")
        if set(config.get("motors", {})) != set(names) or set(config.get("calibration", {})) != set(names):
            raise ValueError("Configuration needs all six calibrated motors.")
        for index, joint in enumerate(names, 1):
            motor, cal = config["motors"][joint], config["calibration"][joint]
            if any(type(motor.get(k)) is not int or not 0 <= motor[k] <= 254 for k in ("p", "i", "d")) or any(type(motor.get(k)) is not int or not 0 <= motor[k] <= 1000 for k in ("power_on_cap", "active_cap")) or motor["active_cap"] > motor["power_on_cap"]:
                raise ValueError(f"{joint}: invalid gain or output cap.")
            if cal.get("id") != index or cal.get("drive_mode") not in (0, 1) or any(type(cal.get(k)) is not int for k in ("homing_offset", "range_min", "range_max")) or abs(cal["homing_offset"]) > 2047 or not 0 <= cal["range_min"] < cal["range_max"] <= 4095:
                raise ValueError(f"{joint}: invalid calibration identity.")
        metadata = config.get("verification")
        if metadata is not None:
            import json
            import math
            if not isinstance(metadata, dict) or len(json.dumps(metadata, allow_nan=False)) > 8000000:
                raise ValueError("Invalid or oversized verification metadata.")
            if "name" in metadata and (not isinstance(metadata["name"], str) or len(metadata["name"]) > 80):
                raise ValueError("Invalid physical arm name.")
            settings = metadata.get("settings")
            if settings is not None:
                if settings.get("schema_version") != 1 or not settings.get("joints") or len(set(settings["joints"])) != len(settings["joints"]) or any(j not in names for j in settings["joints"]):
                    raise ValueError("Invalid verification joints.")
                for key, low, high in (("amplitude", .1, 10), ("tolerance", .1, 5), ("hold_ms", 500, 5000), ("step_size", .1, 5), ("endpoint_inset", 0, 10)):
                    value = settings.get(key)
                    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high or (key == "hold_ms" and value != int(value)):
                        raise ValueError("Invalid verification criteria.")
                for joint in settings["joints"]:
                    bounds = settings.get("limits", {}).get(joint)
                    if not isinstance(bounds, list) or len(bounds) != 2 or any(type(v) not in (int, float) or not math.isfinite(v) for v in bounds) or bounds[0] >= bounds[1]:
                        raise ValueError("Invalid verification limits.")
            report = metadata.get("report")
            if report is not None:
                if report.get("schema_version") != 1 or report.get("outcome") not in ("completed", "failed", "stopped") or not isinstance(report.get("steps"), list) or len(report["steps"]) > 2048:
                    raise ValueError("Invalid verification report.")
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
                inspect(report)
    return configs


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
