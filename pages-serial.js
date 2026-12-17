"use strict";

// Feetech STS protocol used by LeRobot’s SO-101 follower.
const SERIAL_JOINTS = Object.keys(JOINTS);
const SERVO_ID = Object.fromEntries(SERIAL_JOINTS.map((joint, index) => [joint, index + 1]));
const TICK_DEGREES = 360 / 4095;
const SERIAL_REG = Object.freeze({model: 3, limits: 9, maxLimit: 11, offset: 31, mode: 33,
  torque: 40, goal: 42, lock: 55, position: 56});
const serialDelay = milliseconds => new Promise(resolve => setTimeout(resolve, milliseconds));

function servoPacket(id, instruction, args) {
  const body = [id, args.length + 2, instruction, ...args];
  return Uint8Array.of(255, 255, ...body, (~body.reduce((sum, byte) => sum + byte, 0)) & 255);
}

function word(bytes, offset = 0) {
  return bytes[offset] | (bytes[offset + 1] << 8);
}

class ServoSerial {
  static async open(port) {
    if (!port.getInfo().usbVendorId) throw new Error("Choose the USB serial adapter connected to the arm.");
    await port.open({baudRate: 1_000_000});
    return new ServoSerial(port);
  }

  constructor(port) {
    this.port = port;
    this.reader = port.readable.getReader();
    this.writer = port.writable.getWriter();
    this.buffer = [];
    this.readTask = this.listen();
    this.closed = false;
  }

  async listen() {
    try {
      for (;;) {
        const {done, value} = await this.reader.read();
        if (done) break;
        for (const byte of value) this.buffer.push(byte);
        this.receive();
      }
    } catch (error) {
      this.failure = error;
    } finally {
      this.failure ??= new Error("The USB serial port closed.");
      this.pending?.reject(this.failure);
    }
  }

  receive() {
    while (this.buffer.length >= 6) {
      if (this.buffer[0] !== 255 || this.buffer[1] !== 255 ||
          this.buffer[3] < 2 || this.buffer[3] > 48) {
        this.buffer.shift();
        continue;
      }
      const size = this.buffer[3] + 4;
      if (this.buffer.length < size) return;
      const frame = this.buffer.splice(0, size);
      const valid = (frame.slice(2).reduce((sum, byte) => sum + byte, 0) & 255) === 255;
      const pending = this.pending;
      if (!valid || !pending || frame[2] !== pending.id) continue;
      if (frame.length === pending.echo.length && frame.every((byte, i) => byte === pending.echo[i])) continue;
      if (frame[4]) pending.reject(new Error(`Servo ${frame[2]} reported status 0x${frame[4].toString(16)}.`));
      else if (frame[3] === pending.count + 2) pending.resolve(frame.slice(5, -1));
    }
  }

  async read(id, address, count) {
    if (this.failure) throw this.failure;
    if (this.pending) throw new Error("The serial bus is busy.");
    const packet = servoPacket(id, 2, [address, count]);
    let timer;
    try {
      return await new Promise((resolve, reject) => {
        this.pending = {id, count, resolve, reject, echo: packet};
        timer = setTimeout(() => {
          this.failure = new Error(`Servo ${id} did not respond. Check arm power, cabling, and the selected USB port.`);
          reject(this.failure);
        }, 450);
        this.writer.write(packet).catch(reject);
      });
    } finally {
      clearTimeout(timer);
      this.pending = undefined;
    }
  }

  async write(address, values, bytes) {
    if (this.failure) throw this.failure;
    const args = Object.entries(values).flatMap(([joint, value]) =>
      bytes === 1 ? [SERVO_ID[joint], value] : [SERVO_ID[joint], value & 255, value >> 8]);
    await this.writer.write(servoPacket(254, 131, [address, bytes, ...args]));
  }

  async close() {
    if (this.closed) return;
    this.closed = true;
    await this.reader.cancel().catch(() => {});
    await this.readTask;
    this.reader.releaseLock();
    this.writer.releaseLock();
    await this.port.close();
  }

  async calibrationRegisters(checkpoint) {
    const calibration = {};
    for (const [joint, id] of Object.entries(SERVO_ID)) {
      const model = await this.read(id, SERIAL_REG.model, 2);
      if (checkpoint) await checkpoint();
      if (word(model) !== 777) {
        throw new Error(`Servo ${id} is not an STS3215. Check the selected controller.`);
      }
      const range = await this.read(id, SERIAL_REG.limits, 4);
      if (checkpoint) await checkpoint();
      const config = await this.read(id, SERIAL_REG.offset, 3);
      if (checkpoint) await checkpoint();
      const range_min = word(range), range_max = word(range, 2);
      const offset = word(config);
      calibration[joint] = {id, mode: config[2], homing_offset: (offset & 2048 ? -1 : 1) * (offset & 2047),
                            range_min, range_max};
    }
    return calibration;
  }

  async calibration(checkpoint) {
    const registers = await this.calibrationRegisters(checkpoint);
    return Object.fromEntries(SERIAL_JOINTS.map(joint => {
      const {id, mode, homing_offset, range_min, range_max} = registers[joint];
      if (mode !== 0 || range_max > 4095 || range_max - range_min < 20 ||
          (joint !== "wrist_roll" && range_min === 0 && range_max === 4095)) {
        throw new Error(`${JOINTS[joint]} needs calibration. In Calibrate, choose Calibrate new arm or Restore assigned calibration.`);
      }
      return [joint, {id, drive_mode: 0, homing_offset, range_min, range_max}];
    }));
  }

  async writeVerified(register, values, bytes) {
    await this.write(register, values, bytes);
    await serialDelay(25);
    for (const [joint, expected] of Object.entries(values)) {
      const data = await this.read(SERVO_ID[joint], register, bytes);
      if ((bytes === 1 ? data[0] : word(data)) !== expected) {
        throw new Error(`${JOINTS[joint]} did not verify calibration register ${register}.`);
      }
    }
  }

  setCalibrationControl(register, value) {
    return this.writeVerified(register, Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, value])), 1);
  }

  async writeCalibration(registers, previous) {
    const values = read => Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, read(registers[joint])]));
    const writeRegisters = async data => {
      const field = key => Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, data[joint][key]]));
      await this.writeVerified(SERIAL_REG.limits, values(() => 0), 2);
      await this.writeVerified(SERIAL_REG.maxLimit, field("range_max"), 2);
      await this.writeVerified(SERIAL_REG.limits, field("range_min"), 2);
      await this.writeVerified(SERIAL_REG.offset, Object.fromEntries(SERIAL_JOINTS.map(joint => {
        const offset = data[joint].homing_offset;
        return [joint, offset < 0 ? 2048 | -offset : offset];
      })), 2);
      await this.writeVerified(SERIAL_REG.mode, field("mode"), 1);
    };
    let unlocked = false;
    try {
      await this.setCalibrationControl(SERIAL_REG.torque, 0);
      unlocked = true;
      await this.setCalibrationControl(SERIAL_REG.lock, 0);
      await writeRegisters(registers);
      await this.setCalibrationControl(SERIAL_REG.lock, 1);
    } catch (error) {
      if (!unlocked) throw error;
      try {
        await this.setCalibrationControl(SERIAL_REG.lock, 0);
        await writeRegisters(previous);
        await this.setCalibrationControl(SERIAL_REG.lock, 1);
      } catch {
        throw new Error(`${error.message} The original settings could not be verified. Reconnect and restore a saved calibration before running a route.`);
      }
      throw new Error(`${error.message} The original calibration was restored.`);
    }
  }

  async positions({allowFaults = false} = {}) {
    const pose = {}, packets = {}, startedAt = performance.now();
    try {
      for (const [joint, id] of Object.entries(SERVO_ID)) {
        // Registers 56..70 contain position, drive duty, voltage, faults and current.
        const data = await this.read(id, SERIAL_REG.position, 15);
        const position = word(data), load = word(data, 4);
        packets[joint] = {sampled_at: performance.now(), position_raw: position, speed_raw: word(data, 2),
          drive_pct: (load & 1023) / 10, drive_direction: load & 1024 ? -1 : 1,
          voltage: data[6] / 10, temperature: data[7], status: data[9],
          moving: data[10], current_raw: word(data, 13), current_mA: word(data, 13) * 6.5};
        pose[joint] = position;
        if (data[9] && !allowFaults) throw new Error(`${JOINTS[joint]} reported status 0x${data[9].toString(16)}.`);
        if (position > 4095) throw new Error(`${JOINTS[joint]} returned an invalid position.`);
      }
    } catch (error) {
      // Keep only packets received during this scan, including the faulting motor.
      this.feedback = packets;
      this.poseScanIncomplete = true;
      error.incomplete_scan = {started_at:startedAt, read_at:performance.now(), actual_raw:pose, feedback:packets};
      throw error;
    }
    this.feedback = packets;
    this.poseScanIncomplete = false;
    this.lastCompleteScan = {started_at:startedAt, read_at:performance.now(), actual_raw:{...pose},
      sampled_at:Object.fromEntries(Object.entries(packets).map(([joint, packet]) => [joint, packet.sampled_at]))};
    return pose;
  }
}

class ServoRangeError extends Error {
  constructor(arm, joint, raw, source) {
    const {range_min, range_max} = arm.calibration[joint];
    const unit = joint === "gripper" ? "%" : "°";
    const actual = arm.units(joint, raw), minimum = arm.units(joint, range_min), maximum = arm.units(joint, range_max);
    const description = source === "reference" ? "default open-pose reference is outside the current calibration"
      : source === "saved_rest" ? "saved rest is outside the current calibration"
      : source === "target" ? "programmed target is outside its calibrated limits" : "measured position is outside its calibrated limits";
    super(`${JOINTS[joint]} ${description}: ${raw} ticks (${actual.toFixed(2)}${unit}); allowed ${range_min}–${range_max} ticks (${minimum.toFixed(2)}–${maximum.toFixed(2)}${unit}).`);
    this.name = "ServoRangeError";
    this.code = "JOINT_OUT_OF_RANGE";
    this.range_fault = {code: this.code, label: arm.label, joint, source, raw,
      minimum_raw: range_min, maximum_raw: range_max, actual, minimum, maximum, unit};
  }
}

class BrowserFollower {
  constructor(bus, label, calibration, directions, current) {
    this.bus = bus;
    this.label = label;
    this.calibration = calibration;
    this.directions = directions;
    this.current = this.initial = this.rest = current;
    this.moving = false;
    this.holding = false;
    this.torqueReleased = false;
    this.torqueState = "unknown";
    this.bench = createBenchRuntime(this);
  }

  scale(joint) {
    const {range_min, range_max} = this.calibration[joint];
    return joint === "gripper" ? 100 / (range_max - range_min) : TICK_DEGREES;
  }

  origin(joint) {
    const {range_min, range_max} = this.calibration[joint];
    return joint === "gripper" ? range_min : (range_min + range_max) / 2;
  }

  units(joint, raw) {
    return (raw - this.origin(joint)) * this.scale(joint);
  }

  model(raw) {
    return this.bench.model(raw);
  }

  atRest(pose = this.current) {
    return SERIAL_JOINTS.every(joint => Math.abs(this.units(joint, pose[joint]) -
      this.units(joint, this.rest[joint])) <= Math.max(0.5, this.scale(joint)));
  }

  snapshot() {
    return {label: this.label, pose_source:this.bus.poseScanIncomplete ? "last_complete_scan" : "complete_scan",
      pose_read_at:this.bus.lastCompleteScan?.read_at, holding: this.holding, hold_unverified: Boolean(this.holdUnverified),
      pose: Object.fromEntries(SERIAL_JOINTS.map(joint => [joint + ".pos", this.units(joint, this.current[joint])])),
      bench: this.bench.status(this.current), model_pose: this.model(this.current), preview_start: this.model(this.initial),
      range_fault: this.rangeFault ?? null, torque_released: Boolean(this.torqueReleased), torque_state: this.torqueState ?? "unknown", pose_read_error: this.poseReadError, at_rest: this.atRest(), feedback: this.bus.feedback ?? {}, motion_summary: this.motionSummary ?? {}, motion_trace: this.motionTrace ?? [], motion_goals: this.motionGoals ?? {}, motion_failure: this.motionFailure};
  }

  recordDriveFeedback(joints) {
    for (const joint of joints) {
      const feedback = this.bus.feedback?.[joint];
      if (!feedback) continue;
      const previous = this.motionSummary[joint];
      this.motionSummary[joint] = {
        peak_drive_pct: Math.max(previous?.peak_drive_pct ?? 0, feedback.drive_pct),
        peak_current_mA: Math.max(previous?.peak_current_mA ?? 0, feedback.current_mA),
        min_voltage: Math.min(previous?.min_voltage ?? Infinity, feedback.voltage),
        faults: (previous?.faults ?? 0) | feedback.status,
        last: {...feedback},
      };
    }
  }

  driveFailureDetails(targets, actual = this.current) {
    return Object.entries(targets).map(([joint, raw]) => {
      const unit = joint === "gripper" ? "%" : "°";
      if (!Object.hasOwn(actual, joint)) return `${JOINTS[joint]} target ${raw} ticks, no encoder packet in the failed scan`;
      const measured = this.units(joint, actual[joint]), target = this.units(joint, raw);
      const summary = this.motionSummary[joint];
      const position = `${JOINTS[joint]} measured ${measured.toFixed(2)}${unit}, target ${target.toFixed(2)}${unit}, error ${Math.abs(measured - target).toFixed(2)}${unit}`;
      return summary ? `${position}; peak drive ${summary.peak_drive_pct.toFixed(1)}%, peak phase current ${summary.peak_current_mA.toFixed(0)}mA, min voltage ${summary.min_voltage.toFixed(2)}V, faults 0x${summary.faults.toString(16)}` : position;
    }).join(" · ");
  }

  validatePositions(pose, source = "current") {
    if (source === "current") {
      const invalid = SERIAL_JOINTS.find(joint => !Number.isInteger(pose?.[joint]) || pose[joint] < 0 || pose[joint] > 4095);
      if (invalid) throw new Error(`${JOINTS[invalid]} encoder read is missing or invalid. Read the arm again; calibration has not been diagnosed.`);
    }
    for (const [joint, raw] of Object.entries(pose)) {
      const {range_min, range_max} = this.calibration[joint];
      if (!Number.isInteger(raw) || (source === "current" && (raw < 0 || raw > 4095))) {
        throw new Error(`${JOINTS[joint]} returned an invalid encoder position. Read the arm again; calibration has not been diagnosed.`);
      }
      if (raw < range_min || raw > range_max) {
        const error = new ServoRangeError(this, joint, raw, source);
        if (source === "current") this.rangeFault = error.range_fault;
        throw error;
      }
    }
    if (source === "current") { this.rangeFault = undefined; this.poseReadError = undefined; }
  }

  verifyStartingPose(expected, actual) {
    if (SERIAL_JOINTS.some(joint =>
      Math.abs(actual[joint] - expected[joint]) * this.scale(joint) > (joint === "gripper" ? 3 : 2))) {
      throw new Error("The arm left the reviewed starting pose. Read the pose and preview again.");
    }
  }

  async benchPrewrite(identity, check, {holding = false, watch} = {}) {
    // Bound configuration batches while the previous recovery goal is live.
    // Only a newly acquired six-packet scan advances its watchdog.
    const checkpoint = watch && (async () => {
      if (this.stopped) throw new Error("Movement stopped before the next servo write.");
      if (performance.now() - watch.window.last_read_at >= 100) {
        this.current = await this.bus.positions();
        watch.observe(this.current);
      }
    });
    await this.bench.checkConfig(identity, true, checkpoint);
    if (holding) {
      // A partial scan must not leave a previous verified hold displayed.
      this.holding = false; this.torqueState = "unknown"; this.holdUnverified = true; this.torqueReleased = false;
      for (const j of SERIAL_JOINTS) {
        if ((await this.bus.read(SERVO_ID[j], SERIAL_REG.torque, 1))[0] !== 1)
          throw new Error(j + ": torque hold was lost. Review the arm.");
        if (checkpoint) await checkpoint();
      }
      this.holding = true; this.torqueState = "on"; this.holdUnverified = false;
    }
    this.current = await this.bus.positions();
    if (this.stopped) throw new Error("Movement stopped before the next servo write.");
    const sample = this.bench.readSample(this.current);
    const guard = check(this.current);
    this.bench.readSample(this.current);
    return {guard, sample};
  }

  async holdCurrentPose(identity = this.benchConfig, check = raw => this.bench.checkPose(raw), holdingEvidence) {
    if (this.holding || this.stopped) return;
    await this.benchPrewrite(identity, check);
    if (this.stopped) throw new Error("Hold stopped.");
    // Goals must not be changed while torque is already on: that can move the
    // arm immediately. Require a complete all-off register scan first.
    const requireTorqueOff = async () => {
      this.torqueState = "unknown"; this.holdUnverified = true; this.torqueReleased = false;
      const torque = [];
      for (const joint of SERIAL_JOINTS) torque.push((await this.bus.read(SERVO_ID[joint], SERIAL_REG.torque, 1))[0]);
      if (!torque.every(value => value === 0)) throw new Error("Torque is not verified off on all motors. Support the arm and release torque before enabling hold.");
      this.torqueState = "off"; this.torqueReleased = true; this.holdUnverified = false;
    };
    const preloadGoals = async target => {
      if (holdingEvidence) holdingEvidence.stationary_preload = {status:"attempted", targets_raw:{...target}};
      await this.bus.write(SERIAL_REG.goal, target, 2);
      if (holdingEvidence) holdingEvidence.stationary_preload.status = "sent";
      for (const [joint, id] of Object.entries(SERVO_ID)) {
        const goal = word(await this.bus.read(id, SERIAL_REG.goal, 2));
        if (goal !== target[joint]) throw new Error(`${JOINTS[joint]} did not accept its holding position.`);
      }
    };
    await requireTorqueOff();
    if (this.stopped) throw new Error("Hold stopped.");
    let hold = {...this.current};
    for (let attempt = 0; attempt < 2; attempt++) {
      await preloadGoals(hold);
      if (this.stopped) return;
      let checkingJitterCorridor = false;
      try {
        await this.benchPrewrite(identity, raw => {
          check(raw);
          const changed = Object.fromEntries(SERIAL_JOINTS.filter(j=>raw[j]!==hold[j]).map(j=>[j,hold[j]]));
          if (Object.keys(changed).length) {
            this.bench.requireMatch();
            this.bench.checkExpected(raw,hold);
            // Existing goals were read back exactly. Even small observed jitter
            // can imply a correction at torque-on. Require its whole ordinary
            // envelope, including all asynchronous orders for multiple axes.
            checkingJitterCorridor = true;
            this.bench.checkEdge(raw,changed);
            checkingJitterCorridor = false;
          }
        });
        break;
      } catch (error) {
        if (attempt === 0 && checkingJitterCorridor && /movement corridor outside raw calibration/.test(error.message)) {
          await requireTorqueOff();
          if (this.stopped) throw new Error("Hold stopped.");
          hold = {...this.current};
          continue;
        }
        throw error;
      }
    }
    if (this.stopped) return;
    this.torqueReleased = false;
    this.torqueState = "unknown";
    this.holdUnverified = true;
    await this.bus.write(SERIAL_REG.torque, Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 1])), 1);
    for (const joint of SERIAL_JOINTS) {
      if ((await this.bus.read(SERVO_ID[joint], SERIAL_REG.torque, 1))[0] !== 1) throw new Error(`${JOINTS[joint]} torque hold could not be verified. Keep supporting the arm.`);
    }
    this.holding = true;
    this.holdUnverified = false;
    this.torqueState = "on";
  }

  target(joint, goal) {
    const {range_min, range_max} = this.calibration[joint];
    if (!Number.isFinite(goal)) throw new Error(`${JOINTS[joint]} target must be a finite number.`);
    const raw = Math.round(this.origin(joint) + goal / this.scale(joint));
    if (!(this.units(joint, range_min) <= goal && goal <= this.units(joint, range_max))) {
      throw new ServoRangeError(this, joint, raw, "target");
    }
    return raw;
  }

  async moveTo(joint, target, expected, criteria = {}) {
    const [result] = await this.moveTogether({[joint]: target}, expected, criteria);
    return result;
  }

  resetMotionEvidence() {
    this.motionSummary = {};
    this.motionTrace = [];
    this.motionGoals = {};
    this.motionFailure = undefined;
  }

  recordMotionFailure(error, targets, context = {}) {
    if (this.motionFailure?.actual_raw) return;
    const partial = error.incomplete_scan;
    const previous = partial && this.bus.lastCompleteScan;
    this.motionFailure = {...this.motionFailure, ...context, code:this.motionFailure?.code ?? "MOTION_CHECK_FAILED",
      reason:String(error.message), targets_raw:{...targets},
      actual_raw:{...(partial ? partial.actual_raw : this.current)},
      measurement_source:partial ? "incomplete_scan" : "complete_scan",
      feedback:JSON.parse(JSON.stringify(partial ? partial.feedback : this.bus.feedback ?? {})),
      ...(partial ? {scan_started_at:partial.started_at, read_at:partial.read_at,
        last_complete_scan:previous && {...previous, bench:this.bench.status(previous.actual_raw), model_pose:this.model(previous.actual_raw)}}
        : {read_at:this.bus.lastCompleteScan?.read_at, bench:this.bench.status(this.current)})};
  }

  async holdAfterFailure(joints, error) {
    // `joints` identifies goals already issued; a subsequent torque read
    // failure must not prevent an attempt to stop those still moving.
    if (!joints.length) return;
    try {
      // A motor fault must not prevent stopping the other active joints.
      this.current = await this.bus.positions({allowFaults:true});
      if (this.motionFailure) {
        this.motionFailure.abort_hold_raw = {...this.current};
        this.motionFailure.abort_read_at = performance.now();
      }
      const hold = {};
      for (const joint of joints) {
        const value = this.current?.[joint];
        if (!Number.isInteger(value) || value < 0 || value > 4095) {
          throw new Error(`${JOINTS[joint] ?? joint} has no valid holding encoder value.`);
        }
        const {range_min, range_max} = this.calibration[joint];
        hold[joint] = Math.max(range_min, Math.min(range_max, value));
      }
      await this.bus.write(SERIAL_REG.goal, hold, 2);
      for (const [joint, target] of Object.entries(hold)) {
        const goal = word(await this.bus.read(SERVO_ID[joint], SERIAL_REG.goal, 2));
        if (goal !== target) throw new Error(`${JOINTS[joint]} did not accept its holding position.`);
      }
    } catch {
      throw new Error(`${error.message} Could not hold the measured position; use the power cutoff if motion continues.`, {cause:error});
    }
  }

  async moveTogether(targets, expected, criteria = {}) {
    const toleranceUnits = criteria.tolerance ?? 0.5, holdMS = criteria.hold_ms ?? 500;
    const intermediateReference = criteria.stationary_reference === "reviewed_intermediate_pose";
    if (!Number.isFinite(toleranceUnits) || toleranceUnits < 0.1 || toleranceUnits > 5 ||
        !Number.isInteger(holdMS) || holdMS < 500 || holdMS > 5000) throw new Error("Invalid movement verification criteria.");
    if (criteria.stationary_raw !== undefined) {
      if (!criteria.stationary_raw || SERIAL_JOINTS.some(joint => !Number.isInteger(criteria.stationary_raw[joint]))) throw new Error(intermediateReference ? "Invalid stationary reviewed intermediate pose." : "Invalid stationary saved rest.");
      this.validatePositions(criteria.stationary_raw, "saved_rest");
    }
    this.validatePositions(targets, "target");
    this.moving = true;
    this.activeJoints = Object.keys(targets);
    this.resetMotionEvidence();
    let issued = false;
    const step = criteria.bench_step, recovery = step?.kind === "lift_away";
    const identity = criteria.bench_config ?? this.benchConfig;
    const recoveryState = criteria.recovery_state ?? {};
    const checkEdge = raw => {
      this.bench.requireMatch();
      this.bench.checkExpected(raw, expected);
      return this.bench.checkEdge(raw, targets, step);
    };
    try {
      this.current = await this.bus.positions();
      recoveryState.watch?.observe(this.current);
      this.validatePositions(this.current);
      this.verifyStartingPose(expected, this.current);
      if (criteria.stationary_raw && SERIAL_JOINTS.some(joint => {
        const reviewed = Object.hasOwn(targets, joint) ? expected[joint] : criteria.stationary_raw[joint];
        return Math.abs(this.current[joint] - reviewed) * this.scale(joint) > toleranceUnits;
      })) throw new Error(intermediateReference ? "The verification starting pose left the reviewed intermediate pose/target tolerance." : "The verification starting pose left the reviewed saved rest/target tolerance.");
      checkEdge(this.current);
      const checkPrewrite = raw => { recoveryState.watch?.observe(raw); return checkEdge(raw); };
      await this.holdCurrentPose(identity, checkPrewrite);
      const {guard, sample} = await this.benchPrewrite(identity, checkPrewrite, {holding:true, watch:recoveryState.watch});
      if (this.stopped) throw new Error("Movement stopped.");
      const fresh = {...this.current};
      const axes = Object.entries(targets).map(([joint, target]) => {
        const before = this.current[joint], scale = this.scale(joint);
        return {joint, target, before, scale, bestError: Math.abs(target - before),
                tolerance: criteria.tolerance === undefined ? Math.max(1, Math.floor(0.5 / scale)) : Math.floor(toleranceUnits / scale + 1e-9),
                pathMargin: Math.max(1, Math.floor(5 / scale)), lastProgress: performance.now()};
      });
      const start = performance.now();
      const timeout = Math.max(10000, ...axes.map(axis => axis.bestError * axis.scale * 200 + 8000));
      let settledSince;
      const window = this.bench.startFeedbackWindow(start, sample);

      if (this.stopped) throw new Error("Movement stopped. Review the arm pose.");
      // Like Bambot, send the complete reviewed target in one synchronized write.
      // The servo's configured speed/acceleration control the physical movement.
      if (!guard.no_write) {
        recoveryState.watch = recovery ? this.bench.startRecoveryWatch(fresh, step, true, window, recoveryState.watch) : undefined;
        issued = true;
        await this.bus.write(SERIAL_REG.goal, targets, 2);
      } else {
        // A skipped waypoint leaves the previous servo goal and its peak live.
        if (recoveryState.watch) recoveryState.watch.includeWaypoint(fresh, step);
        else recoveryState.watch = this.bench.startRecoveryWatch(fresh, step, false, window);
      }
      for (const {joint, target} of guard.no_write ? [] : axes) {
        if (this.stopped) throw new Error("Movement stopped. Review the arm pose.");
        const goal = word(await this.bus.read(SERVO_ID[joint], SERIAL_REG.goal, 2));
        this.motionGoals[joint] = {commanded_raw: target, readback_raw: goal};
        if (goal !== target) throw new Error(`${JOINTS[joint]} did not accept its final target.`);
      }
      while (true) {
        if (this.stopped) throw new Error("Movement stopped. Review the arm pose.");
        this.current = await this.bus.positions();
        this.recordDriveFeedback(this.activeJoints);
        const now = performance.now();
        const stationaryRaw = criteria.stationary_raw ?? expected;
        const inactive = SERIAL_JOINTS.filter(joint => !Object.hasOwn(targets, joint));
        const samples = (reference, kind, tolerance) => inactive.map(joint => ({
          reference: kind,
          joint, actual_raw: this.current[joint], expected_raw: reference[joint],
          measured: this.units(joint, this.current[joint]), expected: this.units(joint, reference[joint]),
          error: Math.abs(this.current[joint] - reference[joint]) * this.scale(joint),
          tolerance: tolerance ?? (joint === "gripper" ? 3 : 2),
        }));
        const reviewed = samples(expected, "reviewed_start");
        const stationary = samples(stationaryRaw, intermediateReference ? "reviewed_intermediate_pose" : "saved_rest", Math.min(.5,toleranceUnits));
        this.motionTrace.push({elapsed_ms: now - start, actual_raw: {...this.current},
          command_start_raw:{...fresh}, targets_raw: {...targets}, goals: JSON.parse(JSON.stringify(this.motionGoals)),
          errors: Object.fromEntries(axes.map(({joint, target, scale}) => [joint, Math.abs(this.current[joint] - target) * scale])),
          reviewed_raw: {...expected},
          stationary_raw: {...stationaryRaw}, stationary_tolerance: criteria.stationary_raw ? toleranceUnits : undefined,
          stationary_errors: Object.fromEntries(stationary.map(({joint, error}) => [joint, error])),
          feedback: JSON.parse(JSON.stringify(this.bus.feedback ?? {}))});
        if (this.motionTrace.length > 256) this.motionTrace.shift();
        let progressing = true;
        if (recovery) {
          progressing = recoveryState.watch.observe(this.current);
          if (guard.no_write) progressing = (this.current[step.joint] - step.raw_target) *
            Math.sign(step.raw_target - step.expected_raw[step.joint]) >= 0;
        } else {
          this.bench.readSample(this.current, window);
          this.bench.checkPose(this.current);
        }
        const fromFresh = samples(fresh, "bench_start", .5).filter(s=>fresh[s.joint]!==stationaryRaw[s.joint]);
        const drift = [...reviewed, ...stationary, ...fromFresh].filter(sample => sample.error > sample.tolerance);
        if (drift.length) {
          this.motionFailure = {code: "STATIONARY_JOINT_DRIFT", joints: drift};
          const details = drift.map(sample => {
            const unit = sample.joint === "gripper" ? "%" : "°";
            return `${JOINTS[sample.joint]} measured ${sample.measured.toFixed(2)}${unit} (${sample.actual_raw} ticks), expected ${sample.expected.toFixed(2)}${unit} (${sample.expected_raw} ticks), error ${sample.error.toFixed(2)}${unit}, tolerance ${sample.tolerance.toFixed(2)}${unit}`;
          }).join("; ");
          const reason = drift.some(sample => sample.reference === "reviewed_start") ? "The arm left the reviewed starting pose" : `A stationary joint left the ${intermediateReference ? "reviewed intermediate pose" : "saved rest"} tolerance during movement`;
          throw new Error(`${reason}: ${details}.`);
        }
        if (this.stopped) throw new Error("Movement stopped. Review the arm pose.");
        const arrived = progressing && axes.every(({joint, target, tolerance}) => Math.abs(this.current[joint] - target) <= tolerance);
        for (const axis of axes) {
          const {joint, before, target, tolerance, pathMargin} = axis;
          const current = this.current[joint], error = Math.abs(target - current);
          if (current < Math.min(before, target) - pathMargin || current > Math.max(before, target) + pathMargin) {
            throw new Error(`${JOINTS[joint]} left the reviewed movement path. Review the live pose.`);
          }
          if ((progressing && error <= tolerance) || error < axis.bestError) {
            axis.bestError = error;
            axis.lastProgress = now;
          }
          // A low-effort integral correction can pause near its target. Keep
          // observing briefly, without widening arrival tolerance or retrying goals.
          const feedback = this.bus.feedback?.[joint];
          const boundedSettling = !recovery && joint !== "gripper" && error * axis.scale <= 1 && now - start < 8000 &&
            feedback && now - feedback.sampled_at >= 0 && now - feedback.sampled_at <= 500 &&
            feedback.status === 0 && feedback.drive_pct >= 0 && feedback.drive_pct <= 30 &&
            feedback.current_mA >= 0 && feedback.current_mA < 800 &&
            feedback.voltage >= 7 && feedback.voltage <= 8 && feedback.temperature < 50;
          if ((now - axis.lastProgress >= 3000 && !boundedSettling) || now - start >= timeout) {
            if (recovery && !progressing) throw new Error(joint + ": recovery made no measured separating progress.");
            const hint = typeof explainMotionStop === "function" ? explainMotionStop({joint, errorUnits: error * axis.scale,
              summary: this.motionSummary[joint], motor: this.motorConfig?.motors?.[joint]}) : "";
            throw new Error(`${JOINTS[joint]} did not reach the target.${hint ? " " + hint : ""} Review the live pose before trying again.`);
          }
        }
        if (arrived) {
          settledSince ??= now;
          const observedThrough = recovery ? recoveryState.watch.window.observed_through : window.observed_through;
          if (observedThrough - settledSince >= holdMS) {
            if (recovery) recoveryState.watch.settled = true;
            return axes.map(({joint, before, target}) => ({joint, no_write:Boolean(guard.no_write), command_start_raw:{...fresh}, before: this.units(joint, before),
              measured: this.units(joint, this.current[joint]), target: this.units(joint, target)}));
          }
        } else {
          settledSince = undefined;
        }
        await serialDelay(50);
      }
    } catch (error) {
      this.recordDriveFeedback(this.activeJoints);
      const watch = recoveryState.watch;
      this.recordMotionFailure(error, !issued && watch?.issued ? {[watch.joint]:watch.target} : targets);
      error.message += ` ${this.driveFailureDetails(targets, this.motionFailure.actual_raw)}.`;
      this.stopped = true;
      recoveryState.watch = undefined;
      await this.holdAfterFailure(issued ? Object.keys(targets) : watch?.issued ? [watch.joint] : [], error);
      throw error;
    } finally {
      this.moving = false;
      this.activeJoints = undefined;
    }
  }

  async close() {
    try {
      if (this.holding || this.holdUnverified) await this.bus.write(SERIAL_REG.torque, Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 0])), 1);
    } finally {
      await this.bus.close();
    }
  }
}
