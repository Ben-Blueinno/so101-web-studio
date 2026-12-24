"use strict";

// Feetech STS protocol used by LeRobot’s SO-101 follower.
const SERIAL_JOINTS = Object.keys(JOINTS);
const SERVO_ID = Object.fromEntries(SERIAL_JOINTS.map((joint, index) => [joint, index + 1]));
const TICK_DEGREES = 360 / 4095;
const SERIAL_REG = Object.freeze({model: 3, limits: 9, maxLimit: 11, offset: 31, mode: 33,
  torque: 40, goal: 42, goalVelocity: 46, lock: 55, position: 56, presentVelocity: 58});
const SETTLE = Object.freeze({
  min_wait_ms: 350, banded_hold_ms: 500, creep_window_ms: 1500,
  creep_min_ticks: 2, release_wait_ms: 500, drive_rise_pct: 3.0,
  overload_ms: 1500, undervoltage_ms: 1000,
});
const HEALTH_DEFAULTS = Object.freeze({
  lowVoltage: 6.8, loadLowVoltage: 6.0, hotCelsius: 55,
  capMarginPercent: 2, fullDrivePercent: 98,
});
function serialHealthConfig() {
  return typeof MOTOR_HEALTH !== "undefined" ? MOTOR_HEALTH : HEALTH_DEFAULTS;
}
function serialMedian(values) {
  if (!values || !values.length) return undefined;
  const sorted = [...values].sort((a, b) => a - b);
  const mid = Math.floor(sorted.length / 2);
  return sorted.length % 2 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
}
function serialDroopDeg(joint) {
  return typeof droopBandDeg === "function" ? droopBandDeg(joint) : 0;
}
function serialDroopTicks(joint) {
  return typeof droopBandTicks === "function" ? droopBandTicks(joint) : 0;
}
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
    this.rxByteCount = 0;
    this.normalQueue = [];
    this.urgentQueue = [];
    this.txRunning = false;
    this.readTask = this.listen();
    this.closed = false;
  }

  rejectQueued(error) {
    for (const q of [this.urgentQueue, this.normalQueue]) {
      while (q.length) q.shift().reject(error);
    }
  }

  enqueue(fn, urgentOrOpts = false) {
    if (this.failure) return Promise.reject(this.failure);
    const opts = typeof urgentOrOpts === "boolean" ? {urgent: urgentOrOpts} : (urgentOrOpts ?? {});
    const urgent = Boolean(opts.urgent);
    const isStale = typeof opts.isStale === "function" ? opts.isStale : null;
    const kind = opts.kind ?? null;
    if (urgent && kind === "base_stop") {
      const kept = [];
      for (const item of this.normalQueue) {
        if (item.kind === "base_drive") item.resolve(undefined);
        else kept.push(item);
      }
      this.normalQueue = kept;
    }
    return new Promise((resolve, reject) => {
      (urgent ? this.urgentQueue : this.normalQueue).push({fn, resolve, reject, isStale, kind});
      this.drainQueue();
    });
  }

  drainQueue() {
    if (this.txRunning) return;
    const item = this.urgentQueue.shift() ?? this.normalQueue.shift();
    if (!item) return;
    this.txRunning = true;
    Promise.resolve()
      .then(() => {
        if (this.failure) throw this.failure;
        if (item.isStale?.()) return undefined;
        return item.fn();
      })
      .then(item.resolve, item.reject)
      .finally(() => {
        this.txRunning = false;
        this.drainQueue();
      });
  }

  async listen() {
    try {
      for (;;) {
        const {done, value} = await this.reader.read();
        if (done) break;
        for (const byte of value) this.buffer.push(byte);
        this.rxByteCount += value.length;
        this.receive();
      }
    } catch (error) {
      this.failure = error;
    } finally {
      this.failure ??= new Error("The USB serial port closed.");
      this.pending?.reject(this.failure);
      this.rejectQueued(this.failure);
    }
  }

  receive() {
    while (this.buffer.length >= 6) {
      if (this.buffer[0] !== 255 || this.buffer[1] !== 255 ||
          this.buffer[3] < 2 || this.buffer[3] > 48) {
        if (this.pending?.probe) this.pending.corruptBytes++;
        this.buffer.shift();
        continue;
      }
      const size = this.buffer[3] + 4;
      if (this.buffer.length < size) return;
      const frame = this.buffer.splice(0, size);
      const valid = (frame.slice(2).reduce((sum, byte) => sum + byte, 0) & 255) === 255;
      const pending = this.pending;
      if (!valid) {
        if (pending?.probe) pending.corruptBytes++;
        continue;
      }
      if (!pending) continue;
      if (frame.length === pending.echo.length && frame.every((byte, i) => byte === pending.echo[i])) continue;
      if (frame[2] !== pending.id) {
        if (pending.probe) pending.corruptBytes++;
        continue;
      }
      if (frame[4]) {
        if (pending.probe) {
          pending.resolve({
            ok: false, status: frame[4],
            error: `Servo ${frame[2]} reported status 0x${frame[4].toString(16)}.`,
            rxBytes: this.rxByteCount - pending.rxStart,
            collision: pending.corruptBytes > 0,
          });
        } else {
          pending.reject(new Error(`Servo ${frame[2]} reported status 0x${frame[4].toString(16)}.`));
        }
      } else if (frame[3] === pending.count + 2) {
        if (pending.probe) {
          if (pending.corruptBytes > 0) {
            pending.resolve({ok: false, collision: true, rxBytes: this.rxByteCount - pending.rxStart});
          } else {
            pending.resolve({ok: true, data: frame.slice(5, -1), rxBytes: this.rxByteCount - pending.rxStart});
          }
        } else {
          pending.resolve(frame.slice(5, -1));
        }
      } else if (pending.probe) {
        pending.corruptBytes++;
      }
    }
  }

  probeRead(id, address, count, timeoutMs = 45) {
    return this.enqueue(async () => {
      if (this.failure) throw this.failure;
      if (this.pending) throw new Error("The serial bus is busy.");
      this.buffer.length = 0;
      const rxStart = this.rxByteCount;
      const packet = servoPacket(id, 2, [address, count]);
      let timer;
      let pendingObj;
      try {
        return await new Promise((resolve, reject) => {
          pendingObj = {id, count, resolve, reject, echo: packet, probe: true, rxStart, corruptBytes: 0};
          this.pending = pendingObj;
          timer = setTimeout(() => {
            const leftover = this.buffer.length;
            const exactEcho = leftover === packet.length && this.buffer.every((b, i) => b === packet[i]);
            const collision = pendingObj.corruptBytes > 0 || (leftover > 0 && !exactEcho);
            this.buffer.length = 0;
            resolve({ok: false, timeout: true, rxBytes: this.rxByteCount - rxStart, collision});
          }, timeoutMs);
          this.writer.write(packet).catch(reject);
        });
      } finally {
        clearTimeout(timer);
        this.pending = undefined;
        this.buffer.length = 0;
      }
    }, false);
  }

  writeReg(id, address, value, bytes = 1) {
    if (!Number.isInteger(id) || id < 1 || id > 253) {
      return Promise.reject(new Error("Servo ID for writeReg must be an integer from 1 to 253."));
    }
    if (!Number.isInteger(address) || address < 0 || address > 255) {
      return Promise.reject(new Error("Register address for writeReg must be an integer from 0 to 255."));
    }
    if (!Number.isFinite(value)) {
      return Promise.reject(new Error("Register value for writeReg must be a finite number."));
    }
    if (bytes !== 1 && bytes !== 2) {
      return Promise.reject(new Error("Register width for writeReg must be 1 or 2 bytes."));
    }
    return this.enqueue(async () => {
      if (this.failure) throw this.failure;
      const args = bytes === 1
        ? [address, value & 255]
        : [address, value & 255, (value >> 8) & 255];
      await this.writer.write(servoPacket(id, 3, args));
    }, false);
  }

  read(id, address, count) {
    return this.enqueue(async () => {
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
    }, false);
  }

  write(address, values, bytes, {urgent = false} = {}) {
    return this.enqueue(async () => {
      if (this.failure) throw this.failure;
      const args = Object.entries(values).flatMap(([joint, value]) =>
        bytes === 1 ? [SERVO_ID[joint], value] : [SERVO_ID[joint], value & 255, (value >> 8) & 255]);
      await this.writer.write(servoPacket(254, 131, [address, bytes, ...args]));
    }, urgent);
  }

  writeById(address, idValues, bytes, {urgent = false, isStale = null, kind = null} = {}) {
    return this.enqueue(async () => {
      if (this.failure) throw this.failure;
      const entries = Array.isArray(idValues)
        ? idValues
        : Object.entries(idValues).map(([id, value]) => [Number(id), value]);
      const args = entries.flatMap(([id, value]) =>
        bytes === 1 ? [id, value & 255] : [id, value & 255, (value >> 8) & 255]);
      await this.writer.write(servoPacket(254, 131, [address, bytes, ...args]));
    }, {urgent, isStale, kind});
  }

  async writeVerifiedById(address, idValues, bytes) {
    const entries = Array.isArray(idValues)
      ? idValues
      : Object.entries(idValues).map(([id, value]) => [Number(id), value]);
    await this.writeById(address, entries, bytes);
    await serialDelay(25);
    for (const [id, expected] of entries) {
      const data = await this.read(id, address, bytes);
      const actual = bytes === 1 ? data[0] : word(data);
      const mask = bytes === 1 ? 255 : 65535;
      if (actual !== (expected & mask)) {
        throw new Error(`Servo ${id} did not verify register ${address}.`);
      }
    }
  }

  async readFeedbackById(id) {
    const data = await this.read(id, SERIAL_REG.position, 15);
    const position = word(data), speedWord = word(data, 2), load = word(data, 4);
    return {
      sampled_at: performance.now(),
      position_raw: position,
      speed_raw: speedWord,
      velocity_raw: (speedWord & 32768) ? -(speedWord & 32767) : (speedWord & 32767),
      drive_pct: (load & 1023) / 10,
      drive_direction: load & 1024 ? -1 : 1,
      voltage: data[6] / 10,
      temperature: data[7],
      status: data[9],
      moving: data[10],
      current_raw: word(data, 13),
      current_mA: word(data, 13) * 6.5,
    };
  }

  async close() {
    if (this.closed) return;
    this.closed = true;
    this.failure ??= new Error("The USB serial port closed.");
    this.rejectQueued(this.failure);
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
    this.watches = Object.fromEntries(SERIAL_JOINTS.map(j => [j, {state: "idle"}]));
    this.watchAlert = null;
    this.incompleteWatchScans = 0;
    this.armedOverloadSince = {};
    this.armedLowVoltageSince = {};
    this.telemetryHistory = Object.fromEntries(SERIAL_JOINTS.map(j => [
      j, {drive_pct: [], voltage: [], temperature: [], current_mA: []},
    ]));
    this.pushTelemetrySamples(SERIAL_JOINTS);
  }

  pushTelemetrySamples(joints = SERIAL_JOINTS) {
    for (const j of joints) {
      const fb = this.bus.feedback?.[j];
      if (!fb || typeof fb !== "object") continue;
      const hist = this.telemetryHistory[j];
      if (!hist) continue;
      for (const field of ["drive_pct", "voltage", "temperature", "current_mA"]) {
        const val = fb[field];
        if (!Number.isFinite(val)) continue;
        const buf = hist[field];
        buf.push(val);
        if (buf.length > 5) buf.shift();
      }
    }
  }

  telemetryMedians() {
    const out = {};
    for (const j of SERIAL_JOINTS) {
      const hist = this.telemetryHistory[j];
      out[j] = {
        drive_count: hist.drive_pct.length,
        drive_med: hist.drive_pct.length ? serialMedian(hist.drive_pct) : null,
        voltage_count: hist.voltage.length,
        voltage_med: hist.voltage.length ? serialMedian(hist.voltage) : null,
        temp_count: hist.temperature.length,
        temp_med: hist.temperature.length ? serialMedian(hist.temperature) : null,
      };
    }
    return out;
  }

  armedWatchJoints() {
    return SERIAL_JOINTS.filter(j => this.watches[j]?.state === "armed");
  }

  invalidateHold() {
    this.holding = false;
    this.holdUnverified = true;
    this.torqueState = "unknown";
  }

  hasArmedWatches() {
    return SERIAL_JOINTS.some(j => this.watches[j]?.state === "armed");
  }

  resetWatchTimers(joints = SERIAL_JOINTS) {
    for (const j of joints) {
      delete this.armedOverloadSince[j];
      delete this.armedLowVoltageSince[j];
    }
  }

  clearWatches(state = "idle", {clearAlert = false} = {}) {
    for (const j of SERIAL_JOINTS) this.watches[j] = {state};
    this.resetWatchTimers(SERIAL_JOINTS);
    this.incompleteWatchScans = 0;
    if (clearAlert) this.watchAlert = null;
  }

  isMovingOrFar(j, activeTargets = {}) {
    if (Object.hasOwn(activeTargets, j)) return true;
    const w = this.watches[j];
    if (!w || w.state === "idle") return false;
    if (w.state === "moving") return true;
    if (!Number.isInteger(this.current?.[j]) || !Number.isInteger(w.target_raw)) return true;
    if (Math.abs(this.current[j] - w.target_raw) > (w.band_ticks ?? 0)) return true;
    if (w.expected_raw !== undefined && Math.abs(this.current[j] - w.expected_raw) > (w.band_ticks ?? 0)) return true;
    return false;
  }

  armedWatchOptions(raw, {droopActive = false, expected = null, exactExpected = false} = {}) {
    const allowed_deg = {}, start_box_rad = {}, raw_extra_bounds = {};
    const tickRad = (2 * Math.PI) / 4095;
    for (const k of SERIAL_JOINTS) {
      const w = this.watches[k];
      if (!w || w.state !== "armed") continue;
      const bandDeg = w.band_deg ?? serialDroopDeg(k);
      const bandTicks = w.band_ticks ?? serialDroopTicks(k);
      if (expected !== null) {
        if (!Number.isInteger(expected[k])) continue;
        if (exactExpected) {
          if (w.target_raw !== expected[k] || (w.expected_raw !== undefined && w.expected_raw !== expected[k])) continue;
        } else if (Math.abs(expected[k] - w.target_raw) > bandTicks ||
            (w.expected_raw !== undefined && Math.abs(expected[k] - w.expected_raw) > bandTicks)) {
          continue;
        }
      }
      allowed_deg[k] = Math.max(.5, bandDeg);
      const exp = w.expected_raw ?? w.target_raw;
      const minLegal = Math.max(w.target_raw, exp) - bandTicks;
      const maxLegal = Math.min(w.target_raw, exp) + bandTicks;
      const q = raw?.[k];
      if (!Number.isInteger(q) || minLegal > maxLegal) continue;
      const rawLo = Math.min(0, minLegal - q);
      const rawHi = Math.max(0, maxLegal - q);
      raw_extra_bounds[k] = [rawLo, rawHi];
      const dir = this.directions?.[k] === -1 ? -1 : 1;
      const mult = k === "gripper" ? (this.bench?.registration?.jaw_rad_per_motor_rad ?? 1) : 1;
      const r1 = dir * rawLo * tickRad * mult;
      const r2 = dir * rawHi * tickRad * mult;
      start_box_rad[k] = [Math.min(r1, r2), Math.max(r1, r2)];
    }
    return {allowed_deg, start_box_rad, raw_extra_bounds, droop_active: Boolean(droopActive)};
  }

  stationaryUnionOptions(raw, stationaryRaw, targets, baseOpts = null) {
    const merged = {
      ...(baseOpts ?? {}),
      start_box_rad: {...(baseOpts?.start_box_rad ?? {})},
      raw_extra_bounds: {...(baseOpts?.raw_extra_bounds ?? {})},
    };
    // Track ONLY newly added idle-joint slack so armed watch joints keep their
    // existing fromFresh drift check on non-exact Python routes.
    const addedSlack = {};
    let expanded = false;
    const tickRad = (2 * Math.PI) / 4095;
    for (const j of SERIAL_JOINTS) {
      if (Object.hasOwn(targets, j) || merged.raw_extra_bounds[j] !== undefined) continue;
      const ref = stationaryRaw?.[j];
      const q = raw?.[j];
      if (!Number.isInteger(ref) || !Number.isInteger(q) || ref === q || Math.abs(q - ref) * this.scale(j) > .5 + 1e-9) continue;
      const baseDrift = Math.floor((.5 + 1e-9) / this.scale(j));
      const {range_min, range_max} = this.calibration[j];
      const lo = Math.max(Math.min(0, ref - q), Math.min(0, range_min + baseDrift - q));
      const hi = Math.min(Math.max(0, ref - q), Math.max(0, range_max - baseDrift - q));
      if (lo < 0 || hi > 0) {
        merged.raw_extra_bounds[j] = [lo, hi];
        const dir = this.directions?.[j] === -1 ? -1 : 1;
        const mult = j === "gripper" ? (this.bench?.registration?.jaw_rad_per_motor_rad ?? 1) : 1;
        const r1 = dir * lo * tickRad * mult || 0;
        const r2 = dir * hi * tickRad * mult || 0;
        merged.start_box_rad[j] = [Math.min(r1, r2), Math.max(r1, r2)];
        addedSlack[j] = [lo, hi];
        expanded = true;
      }
    }
    return {merged, addedSlack, expanded};
  }

  idleDroopCandidates(raw, stationaryRaw, expected, targets, droopBands) {
    if (!droopBands || typeof droopBands !== "object") return [];
    const items = [];
    for (const j of SERIAL_JOINTS) {
      if (Object.hasOwn(targets, j) || this.watches[j]?.state === "armed") continue;
      const bandDeg = serialDroopDeg(j);
      const bandTicks = serialDroopTicks(j);
      if (!(droopBands[j] > 0 && bandDeg > 0 && bandTicks > 0)) continue;
      if (!Number.isInteger(stationaryRaw?.[j]) || !Number.isInteger(raw?.[j])) continue;
      const exp = Number.isInteger(expected?.[j]) ? expected[j] : stationaryRaw[j];
      if (exp !== stationaryRaw[j]) continue;
      const scale = this.scale(j);
      if (Math.abs(raw[j] - stationaryRaw[j]) * scale > .5 + 1e-9 || Math.abs(raw[j] - exp) * scale > .5 + 1e-9) continue;
      const minLegal = Math.max(stationaryRaw[j], exp) - bandTicks;
      const maxLegal = Math.min(stationaryRaw[j], exp) + bandTicks;
      if (minLegal > maxLegal) continue;
      items.push({joint: j, target_raw: stationaryRaw[j], expected_raw: exp, band_deg: bandDeg, band_ticks: bandTicks, minLegal, maxLegal});
    }
    return items;
  }

  mergeIdleDroopOptions(baseOpts, raw, items) {
    const merged = {
      ...(baseOpts ?? {}),
      start_box_rad: {...(baseOpts?.start_box_rad ?? {})},
      raw_extra_bounds: {...(baseOpts?.raw_extra_bounds ?? {})},
    };
    const tickRad = (2 * Math.PI) / 4095;
    for (const item of items) {
      const j = item.joint;
      const prev = merged.raw_extra_bounds[j];
      const rawLo = Math.min(prev ? prev[0] : 0, item.minLegal - raw[j]);
      const rawHi = Math.max(prev ? prev[1] : 0, item.maxLegal - raw[j]);
      merged.raw_extra_bounds[j] = [rawLo, rawHi];
      const dir = this.directions?.[j] === -1 ? -1 : 1;
      const mult = j === "gripper" ? (this.bench?.registration?.jaw_rad_per_motor_rad ?? 1) : 1;
      const r1 = dir * rawLo * tickRad * mult || 0;
      const r2 = dir * rawHi * tickRad * mult || 0;
      merged.start_box_rad[j] = [Math.min(r1, r2) || 0, Math.max(r1, r2) || 0];
    }
    return merged;
  }

  async freezeHealthyWatches(armedJoints, sinkRaw) {
    const hold = {}, skipped = [];
    if (!this.bus.failure) {
      for (const j of armedJoints) {
        const status = this.bus.feedback?.[j]?.status ?? 0;
        const val = sinkRaw?.[j];
        const cal = this.calibration?.[j];
        if (status !== 0 || !Number.isInteger(val) || !cal || val < cal.range_min || val > cal.range_max) {
          skipped.push(j);
          continue;
        }
        hold[j] = val;
      }
    } else {
      skipped.push(...armedJoints);
    }
    const healthy = Object.keys(hold);
    let writeErr = null;
    if (healthy.length > 0) {
      try {
        await this.bus.write(SERIAL_REG.goal, hold, 2);
        for (const [j, target] of Object.entries(hold)) {
          const goal = word(await this.bus.read(SERVO_ID[j], SERIAL_REG.goal, 2));
          if (goal !== target) throw new Error(`${JOINTS[j]} did not accept its holding position.`);
        }
      } catch (err) {
        writeErr = err instanceof Error ? err : new Error(String(err));
      }
    }
    if (writeErr) return writeErr;
    if (skipped.length) return new Error(`Skipped unhealthy watch hold write on ${skipped.map(j => JOINTS[j] ?? j).join(", ")}.`);
    return null;
  }

  healthConfig() {
    const base = serialHealthConfig();
    return this.healthProfile && typeof this.healthProfile === "object" ? {...base, ...this.healthProfile} : base;
  }

  evaluateWatchProtection(armedJoints) {
    const health = this.healthConfig();
    const medians = this.telemetryMedians();
    const now = performance.now();
    const breaches = [];
    for (const j of SERIAL_JOINTS) {
      const med = medians[j];
      if (med.temp_count >= 5 && med.temp_med >= health.hotCelsius) {
        breaches.push({joint: j, reason: `${JOINTS[j]} temperature median ${med.temp_med.toFixed(0)}°C reached ${health.hotCelsius}°C.`});
      }
      if (med.voltage_count >= 5 && Number.isFinite(health.maxVoltage) && med.voltage_med > health.maxVoltage + 0.3) {
        this.voltageUnsafe = true;
        this.tuningUnsafe = true;
        breaches.push({joint: j, reason: `${JOINTS[j]} supply median ${med.voltage_med.toFixed(2)}V exceeded ${health.maxVoltage.toFixed(1)}V maximum.`});
      }
      const latestVolt = this.bus.feedback?.[j]?.voltage;
      if (Number.isFinite(health.maxVoltage) && Number.isFinite(latestVolt) && latestVolt > health.maxVoltage + 0.8) {
        this.voltageUnsafe = true;
        this.tuningUnsafe = true;
        breaches.push({joint: j, reason: `${JOINTS[j]} supply spiked to ${latestVolt.toFixed(2)}V (above ${health.maxVoltage.toFixed(1)}V maximum).`});
      }
      if (med.voltage_count >= 5 && med.voltage_med < health.loadLowVoltage) {
        this.armedLowVoltageSince[j] ??= now;
        if (now - this.armedLowVoltageSince[j] >= SETTLE.undervoltage_ms) {
          breaches.push({joint: j, reason: `${JOINTS[j]} supply median ${med.voltage_med.toFixed(2)}V stayed below ${health.loadLowVoltage.toFixed(1)}V.`});
        }
      } else {
        delete this.armedLowVoltageSince[j];
      }
    }
    for (const j of armedJoints) {
      const med = medians[j];
      const motor = this.motorConfig?.motors?.[j];
      const cap = motor ? Math.min(motor.power_on_cap, motor.active_cap) / 10 : 100;
      const overloadPct = Math.min(60, Math.max(20, cap - health.capMarginPercent));
      if (med.drive_count >= 5 && med.drive_med >= overloadPct) {
        this.armedOverloadSince[j] ??= now;
        if (now - this.armedOverloadSince[j] >= SETTLE.overload_ms) {
          breaches.push({joint: j, reason: `${JOINTS[j]} stationary drive median ${med.drive_med.toFixed(1)}% stayed above ${overloadPct.toFixed(0)}%.`});
        }
      } else {
        delete this.armedOverloadSince[j];
      }
    }
    return breaches;
  }

  async releaseOrAlert(mode, {scanError = null} = {}) {
    if (!["poll", "stop"].includes(mode)) throw new Error("Invalid watch check mode.");
    const armedJoints = this.armedWatchJoints();
    if (!armedJoints.length) return {status: "idle"};
    if (mode === "stop") {
      scanError = null;
      try {
        this.current = await this.bus.positions({allowFaults: true});
        this.pushTelemetrySamples(SERIAL_JOINTS);
      } catch (err) {
        scanError = err instanceof Error ? err : new Error(String(err));
        if (this.bus.feedback) this.pushTelemetrySamples(Object.keys(this.bus.feedback));
      }
    }
    const makeAlert = (code, joint, message, holdErr) => ({
      code, joint, at: Date.now(),
      message: holdErr ? `${message} Could not hold the measured position; use the power cutoff if motion continues.` : message,
    });
    if (this.bus.failure) {
      this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", armedJoints[0],
        `Watch supervision failed: ${this.bus.failure.message}.`, this.bus.failure);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    const sinkRaw = {...this.current, ...(scanError?.incomplete_scan?.actual_raw ?? {})};
    let hardFault = null;
    for (const j of SERIAL_JOINTS) {
      const st = this.bus.feedback?.[j]?.status ?? 0;
      if (st !== 0) {
        hardFault = {joint: j, message: `${JOINTS[j]} reported status 0x${st.toString(16)} during droop watch check.`};
        break;
      }
    }
    if (!hardFault) {
      const subset = scanError?.incomplete_scan?.actual_raw
        ? Object.fromEntries(Object.keys(scanError.incomplete_scan.actual_raw).filter(j => Object.hasOwn(sinkRaw, j)).map(j => [j, sinkRaw[j]]))
        : sinkRaw;
      try {
        this.validatePositions(subset, scanError ? "incomplete" : "current");
      } catch (err) {
        hardFault = {joint: err?.range_fault?.joint ?? armedJoints[0], message: err.message};
      }
    }
    if (hardFault) {
      const holdErr = await this.freezeHealthyWatches(armedJoints, sinkRaw);
      this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", hardFault.joint, hardFault.message, holdErr);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    if (scanError) {
      this.incompleteWatchScans++;
      if (mode === "poll" && this.incompleteWatchScans < 3) {
        return {status: "transient"};
      }
      const holdErr = await this.freezeHealthyWatches(armedJoints, sinkRaw);
      this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", armedJoints[0],
        `Watch supervision scan failed: ${scanError.message}.`, holdErr ?? (mode === "stop"));
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    this.incompleteWatchScans = 0;
    let poseBound;
    try {
      poseBound = this.bench.pose(sinkRaw);
    } catch (err) {
      const holdErr = await this.freezeHealthyWatches(armedJoints, sinkRaw);
      if (holdErr) this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", armedJoints[0],
        `Watch tabletop pose check failed: ${err.message}`, holdErr);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    const breaches = [];
    for (const j of armedJoints) {
      const w = this.watches[j];
      if (Math.abs(sinkRaw[j] - w.target_raw) > w.band_ticks) {
        breaches.push({joint: j, reason: `${JOINTS[j]} drifted beyond its ${w.band_deg.toFixed(1)}° watch target band.`});
      } else if (w.expected_raw !== undefined && Math.abs(sinkRaw[j] - w.expected_raw) > w.band_ticks) {
        breaches.push({joint: j, reason: `${JOINTS[j]} drifted beyond its ${w.band_deg.toFixed(1)}° reviewed pose band.`});
      }
    }
    if (!poseBound.valid) {
      breaches.push({joint: armedJoints[0], reason: `Tabletop clearance lost during watch hold: ${poseBound.reasons.join(", ")}.`});
    }
    breaches.push(...this.evaluateWatchProtection(armedJoints));
    if (breaches.length) {
      const holdErr = await this.freezeHealthyWatches(armedJoints, sinkRaw);
      if (holdErr) this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_DROOP_EXCEEDED", breaches[0].joint, breaches[0].reason, holdErr);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: holdErr ? "faulted" : "idle", alerted: true};
      return {status: "alerted", alert};
    }
    if (mode === "poll") return {status: "ok"};
    const pBefore = {...sinkRaw};
    const holdErr = await this.freezeHealthyWatches(armedJoints, pBefore);
    if (holdErr) {
      this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", armedJoints[0],
        `Could not freeze watched joints on Stop: ${holdErr.message}`, holdErr);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    await serialDelay(SETTLE.release_wait_ms);
    let postErr = null;
    try {
      this.current = await this.bus.positions({allowFaults: true});
      this.pushTelemetrySamples(SERIAL_JOINTS);
    } catch (err) {
      postErr = err instanceof Error ? err : new Error(String(err));
    }
    if (this.bus.failure || postErr) {
      this.invalidateHold();
      const msg = this.bus.failure ? this.bus.failure.message : postErr.message;
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", armedJoints[0],
        `Post-stop watch verification scan failed: ${msg}`, postErr ?? this.bus.failure);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    let postFault = null;
    for (const j of SERIAL_JOINTS) {
      const st = this.bus.feedback?.[j]?.status ?? 0;
      if (st !== 0) {
        postFault = {joint: j, reason: `${JOINTS[j]} reported status 0x${st.toString(16)} after Stop freeze.`};
        break;
      }
    }
    if (!postFault) {
      try { this.validatePositions(this.current); }
      catch (err) { postFault = {joint: err?.range_fault?.joint ?? armedJoints[0], reason: err.message}; }
    }
    if (postFault) {
      this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", postFault.joint, postFault.reason, true);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    let postPose;
    try { postPose = this.bench.pose(this.current); }
    catch (err) {
      this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_CHECK_FAILED", armedJoints[0],
        `Post-stop tabletop pose check failed: ${err.message}`, true);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "faulted", alerted: true};
      return {status: "alerted", alert};
    }
    const postBreaches = [];
    if (!postPose.valid) postBreaches.push({joint: armedJoints[0], reason: `Tabletop clearance failed after Stop freeze: ${postPose.reasons.join(", ")}.`});
    for (const j of armedJoints) {
      if (Math.abs(this.current[j] - pBefore[j]) * this.scale(j) > .5 + 1e-9) {
        postBreaches.push({joint: j, reason: `${JOINTS[j]} slipped more than 0.5° after Stop freeze.`});
      }
    }
    postBreaches.push(...this.evaluateWatchProtection(armedJoints));
    if (postBreaches.length) {
      this.invalidateHold();
      const alert = makeAlert("SETTLE_WATCH_DROOP_EXCEEDED", postBreaches[0].joint, postBreaches[0].reason, true);
      this.watchAlert = alert;
      this.resetWatchTimers(armedJoints);
      for (const j of armedJoints) this.watches[j] = {state: "idle", alerted: true};
      return {status: "alerted", alert};
    }
    this.resetWatchTimers(armedJoints);
    for (const j of armedJoints) this.watches[j] = {state: "idle"};
    return {status: "released"};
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
      range_fault: this.rangeFault ?? null, torque_released: Boolean(this.torqueReleased), torque_state: this.torqueState ?? "unknown", pose_read_error: this.poseReadError, at_rest: this.atRest(), armed_watches: this.armedWatchJoints(), watch_alert: this.watchAlert, telemetry_medians: this.telemetryMedians(), feedback: this.bus.feedback ?? {}, motion_summary: this.motionSummary ?? {}, motion_trace: this.motionTrace ?? [], motion_goals: this.motionGoals ?? {}, motion_failure: this.motionFailure};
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
        this.pushTelemetrySamples(SERIAL_JOINTS);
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
    this.pushTelemetrySamples(SERIAL_JOINTS);
    if (this.stopped) throw new Error("Movement stopped before the next servo write.");
    const sample = this.bench.readSample(this.current);
    const guard = check(this.current);
    this.bench.readSample(this.current);
    return {guard, sample};
  }

  async sampleDroopState(hold, expected, {droopBands} = {}) {
    const raw = await this.bus.positions();
    this.current = raw;
    this.validatePositions(raw);
    this.pushTelemetrySamples(SERIAL_JOINTS);
    this.bench.readSample(raw);
    this.bench.checkPose(raw);
    for (const j of SERIAL_JOINTS) {
      const band = droopBands?.[j] ? serialDroopDeg(j) : 0;
      const maxAllowed = Math.max(.5, band);
      const scale = this.scale(j);
      const errHold = Math.abs(raw[j] - hold[j]) * scale;
      const errExpected = expected ? Math.abs(raw[j] - expected[j]) * scale : errHold;
      if (errHold > maxAllowed + 1e-9 || errExpected > maxAllowed + 1e-9) {
        throw new Error(`${JOINTS[j]} sagged beyond its ${maxAllowed.toFixed(1)}-unit torque-on band.`);
      }
      if (band > 0 && (errHold > .5 + 1e-9 || errExpected > .5 + 1e-9)) {
        this.watches[j] = {
          state: "armed",
          target_raw: hold[j],
          expected_raw: expected?.[j] ?? hold[j],
          band_deg: band,
          band_ticks: serialDroopTicks(j),
          s_eff: Math.sign(raw[j] - hold[j]),
          alerted: false,
        };
      } else {
        this.watches[j] = {state: "idle"};
      }
      this.resetWatchTimers([j]);
    }
  }

  async holdCurrentPose(identity = this.benchConfig, check = raw => this.bench.checkPose(raw), holdingEvidence, options = {}) {
    if (this.holding || this.stopped) return;
    await this.benchPrewrite(identity, check);
    if (this.stopped) throw new Error("Hold stopped.");
    // Goals must not be changed while torque is already on: that can move the
    // arm immediately. Require a complete all-off register scan first.
    const requireTorqueOff = async (allowPrewriteRecoverable = false) => {
      this.torqueState = "unknown"; this.holdUnverified = true; this.torqueReleased = false;
      const torque = [];
      for (const joint of SERIAL_JOINTS) torque.push((await this.bus.read(SERVO_ID[joint], SERIAL_REG.torque, 1))[0]);
      if (!torque.every(value => value === 0)) {
        const cleanBool = torque.every(value => value === 0 || value === 1);
        if (cleanBool && torque.every(value => value === 1)) this.torqueState = "on";
        const error = new Error("Torque is not verified off on all motors. Support the arm and release torque before enabling hold.");
        if (allowPrewriteRecoverable && cleanBool) error.prewriteTorqueNotOff = true;
        throw error;
      }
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
    await requireTorqueOff(true);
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
          await requireTorqueOff(false);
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
    const settleWaitMs = options?.settleWaitMs ?? 0;
    if (settleWaitMs > 0) {
      try {
        for (let elapsed = 0; elapsed < settleWaitMs; elapsed += 100) {
          await serialDelay(Math.min(100, settleWaitMs - elapsed));
          if (this.stopped) throw new Error("Hold stopped.");
        }
        await this.sampleDroopState(hold, options.expected, {droopBands: options.droopBands});
      } catch (err) {
        try {
          await this.holdAfterFailure(SERIAL_JOINTS, err);
        } catch (holdErr) {
          this.invalidateHold();
          throw holdErr;
        }
        this.invalidateHold();
        throw err;
      }
    }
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
    const step = criteria.bench_step, recovery = step?.kind === "lift_away";
    const isJog = criteria.jog === true && !step && Object.keys(targets).length === 1;
    if (criteria.jog === true && !isJog) {
      throw new Error("Invalid movement verification criteria.");
    }
    const continuous = criteria.continuous === true && (step?.kind === "ordinary" || isJog) && Object.keys(targets).length === 1;
    if (criteria.continuous === true && !continuous) {
      throw new Error("Invalid movement verification criteria.");
    }
    if (isJog && (!this.holding || this.holdUnverified)) {
      throw new Error("Verify holding torque in Prepare before using keyboard arm control.");
    }
    const toleranceUnits = criteria.tolerance ?? 0.5, holdMS = criteria.hold_ms ?? 500;
    const intermediateReference = criteria.stationary_reference === "reviewed_intermediate_pose";
    if (!Number.isFinite(toleranceUnits) || toleranceUnits < 0.1 || toleranceUnits > 5 ||
        !Number.isInteger(holdMS) || holdMS < (continuous ? 0 : 500) || holdMS > 5000) throw new Error("Invalid movement verification criteria.");
    if (criteria.stationary_raw !== undefined) {
      if (!criteria.stationary_raw || SERIAL_JOINTS.some(joint => !Number.isInteger(criteria.stationary_raw[joint]))) throw new Error(intermediateReference ? "Invalid stationary reviewed intermediate pose." : "Invalid stationary saved rest.");
      this.validatePositions(criteria.stationary_raw, "saved_rest");
    }
    this.validatePositions(targets, "target");
    this.moving = true;
    this.activeJoints = Object.keys(targets);
    this.resetMotionEvidence();
    let issued = false, protectionAbort = null;
    const newlyArmedIdle = new Set();
    const droopBands = criteria.droop_bands;
    const identity = criteria.bench_config ?? this.benchConfig;
    const recoveryState = criteria.recovery_state ?? {};
    const stationaryRaw = criteria.stationary_raw ?? expected;
    let certifiedFreshSlack = {}, certifiedIdleDroop = {};
    const isExpectedEdgeErr = err => /^(Unproved (simultaneous )?bench step|[a-z_]+: (grouped )?movement corridor outside raw calibration)/.test(String(err?.message ?? ""));
    const armPrewriteDroop = raw => {
      const rollback = [];
      if (recovery || !droopBands || step?.kind !== "ordinary") return rollback;
      for (const j of SERIAL_JOINTS) {
        if (this.watches[j]?.state === "armed" || !Number.isInteger(raw?.[j]) || !Number.isInteger(expected?.[j])) continue;
        if (expected[j] !== stationaryRaw[j]) continue;
        const bandDeg = serialDroopDeg(j);
        const bandTicks = serialDroopTicks(j);
        if (!(droopBands[j] > 0 && bandDeg > 0 && bandTicks > 0)) continue;
        const errTicks = Math.abs(raw[j] - expected[j]);
        const errDeg = errTicks * this.scale(j);
        if (errDeg > .5 + 1e-9 && errTicks <= bandTicks && errDeg <= bandDeg + 1e-9) {
          rollback.push([j, this.watches[j]]);
          this.watches[j] = {
            state: "armed",
            target_raw: expected[j],
            expected_raw: expected[j],
            band_deg: bandDeg,
            band_ticks: bandTicks,
            s_eff: Math.sign(raw[j] - expected[j]) || 1,
            alerted: false,
          };
        }
      }
      return rollback;
    };
    const checkEdge = raw => {
      this.bench.requireMatch();
      if (recovery) {
        this.bench.checkExpected(raw, expected);
        certifiedFreshSlack = {};
        certifiedIdleDroop = {};
        return this.bench.checkEdge(raw, targets, step);
      }
      const rollback = armPrewriteDroop(raw);
      let outRes;
      try {
        const baseOpts = droopBands
          ? this.armedWatchOptions(raw, {droopActive: true, expected, exactExpected: Boolean(step || criteria.stationary_raw)})
          : undefined;
        this.bench.checkExpected(raw, expected, baseOpts?.allowed_deg);
        const {merged: unionOpts, addedSlack: unionSlack, expanded: unionExpanded} = this.stationaryUnionOptions(raw, stationaryRaw, targets, baseOpts);
        const eligibleIdle = droopBands ? this.idleDroopCandidates(raw, stationaryRaw, expected, targets, droopBands) : [];
        if (eligibleIdle.length) {
          const startOpts = unionExpanded ? unionOpts : baseOpts;
          const startSlack = unionExpanded ? unionSlack : {};
          let matched = false;
          try {
            outRes = this.bench.checkEdge(raw, targets, step, this.mergeIdleDroopOptions(startOpts, raw, eligibleIdle));
            certifiedFreshSlack = startSlack;
            certifiedIdleDroop = Object.fromEntries(eligibleIdle.map(it => [it.joint, it]));
            matched = true;
          } catch (edgeErr) {
            if (!isExpectedEdgeErr(edgeErr)) throw edgeErr;
          }
          if (!matched) {
            let accOpts = baseOpts, accSlack = {};
            if (unionExpanded) {
              try {
                outRes = this.bench.checkEdge(raw, targets, step, unionOpts);
                accOpts = unionOpts;
                accSlack = unionSlack;
              } catch (unionErr) {
                if (!isExpectedEdgeErr(unionErr)) throw unionErr;
                outRes = this.bench.checkEdge(raw, targets, step, baseOpts);
              }
            } else {
              outRes = this.bench.checkEdge(raw, targets, step, baseOpts);
            }
            const accIdle = {};
            for (const item of eligibleIdle) {
              const trialOpts = this.mergeIdleDroopOptions(accOpts, raw, [item]);
              try {
                outRes = this.bench.checkEdge(raw, targets, step, trialOpts);
                accOpts = trialOpts;
                accIdle[item.joint] = item;
              } catch (itemErr) {
                if (!isExpectedEdgeErr(itemErr)) throw itemErr;
              }
            }
            certifiedFreshSlack = accSlack;
            certifiedIdleDroop = accIdle;
          }
        } else if (unionExpanded) {
          try {
            outRes = this.bench.checkEdge(raw, targets, step, unionOpts);
            certifiedFreshSlack = unionSlack;
            certifiedIdleDroop = {};
          } catch (edgeErr) {
            if (!isExpectedEdgeErr(edgeErr)) throw edgeErr;
            outRes = this.bench.checkEdge(raw, targets, step, baseOpts);
            certifiedFreshSlack = {};
            certifiedIdleDroop = {};
          }
        } else {
          outRes = this.bench.checkEdge(raw, targets, step, baseOpts);
          certifiedFreshSlack = {};
          certifiedIdleDroop = {};
        }
        if (rollback.length) {
          const preArmed = rollback.map(([j]) => j);
          const breaches = this.evaluateWatchProtection(preArmed);
          if (breaches.length) {
            protectionAbort = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: breaches[0].joint, reason: breaches[0].reason};
            throw new Error(breaches[0].reason);
          }
          this.resetWatchTimers(preArmed);
          for (const j of preArmed) newlyArmedIdle.add(j);
        }
        return outRes;
      } catch (err) {
        if (!protectionAbort) {
          for (const [j, prev] of rollback) this.watches[j] = prev;
        } else {
          for (const [j] of rollback) newlyArmedIdle.add(j);
        }
        throw err;
      }
    };
    try {
      this.current = await this.bus.positions();
      this.pushTelemetrySamples(SERIAL_JOINTS);
      recoveryState.watch?.observe(this.current);
      this.validatePositions(this.current);
      this.verifyStartingPose(expected, this.current);
      if (criteria.stationary_raw && SERIAL_JOINTS.some(joint => {
        const reviewed = Object.hasOwn(targets, joint) ? expected[joint] : criteria.stationary_raw[joint];
        const w = droopBands && !recovery && this.watches[joint]?.state === "armed" &&
          this.watches[joint].target_raw === reviewed &&
          (this.watches[joint].expected_raw === undefined || this.watches[joint].expected_raw === reviewed)
          ? this.watches[joint] : null;
        const err = Math.abs(this.current[joint] - reviewed);
        if (w) return err > w.band_ticks || err * this.scale(joint) > w.band_deg + 1e-9;
        if (droopBands && !recovery && step?.kind === "ordinary" &&
            expected[joint] === criteria.stationary_raw[joint] &&
            droopBands[joint] > 0 && serialDroopDeg(joint) > 0 && serialDroopTicks(joint) > 0 &&
            err <= serialDroopTicks(joint) && err * this.scale(joint) <= serialDroopDeg(joint) + 1e-9) {
          return false;
        }
        return err * this.scale(joint) > toleranceUnits;
      })) throw new Error(intermediateReference ? "The verification starting pose left the reviewed intermediate pose/target tolerance." : "The verification starting pose left the reviewed saved rest/target tolerance.");
      checkEdge(this.current);
      const checkPrewrite = raw => { recoveryState.watch?.observe(raw); return checkEdge(raw); };
      await this.holdCurrentPose(identity, checkPrewrite, undefined, droopBands && !step ? {settleWaitMs: SETTLE.release_wait_ms, droopBands, expected} : undefined);
      const {guard, sample} = await this.benchPrewrite(identity, checkPrewrite, {holding:true, watch:recoveryState.watch});
      if (this.stopped) throw new Error("Movement stopped.");
      const fresh = {...this.current};
      const start = performance.now();
      const axes = Object.entries(targets).map(([joint, target]) => {
        const before = this.current[joint], scale = this.scale(joint);
        const err = Math.abs(target - before);
        return {joint, target, before, scale, bestError: err, creepRefError: err, creepRefAt: start,
                tolerance: criteria.tolerance === undefined ? Math.max(1, Math.floor(0.5 / scale)) : Math.floor(toleranceUnits / scale + 1e-9),
                pathMargin: Math.max(1, Math.floor(5 / scale)), lastProgress: start, bandedBaseDrive: undefined, bandedDriveRising: false};
      });
      if (isJog && axes.some(axis => Math.abs(axis.target - axis.before) * axis.scale > 3.0 + 1e-9)) {
        throw new Error("Keyboard arm step exceeds safe 3° / 3% ceiling.");
      }
      const timeout = Math.max(10000, ...axes.map(axis => axis.bestError * axis.scale * 200 + 8000));
      let settledSince, bandedSettledSince;
      const window = this.bench.startFeedbackWindow(start, sample);

      if (this.stopped) throw new Error("Movement stopped. Review the arm pose.");
      // Like Bambot, send the complete reviewed target in one synchronized write.
      // The servo's configured speed/acceleration control the physical movement.
      if (!guard.no_write) {
        recoveryState.watch = recovery ? this.bench.startRecoveryWatch(fresh, step, true, window, recoveryState.watch) : undefined;
        issued = true;
        for (const joint of Object.keys(targets)) this.watches[joint] = {state: "moving"};
        this.resetWatchTimers(Object.keys(targets));
        this.watchAlert = null;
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
        this.pushTelemetrySamples(SERIAL_JOINTS);
        this.recordDriveFeedback(this.activeJoints);
        const now = performance.now();
        const health = this.healthConfig();
        const medians = this.telemetryMedians();
        for (const j of SERIAL_JOINTS) {
          if (medians[j].temp_count >= 5 && medians[j].temp_med >= health.hotCelsius) {
            const reason = `${JOINTS[j]} temperature median ${medians[j].temp_med.toFixed(0)}°C reached ${health.hotCelsius}°C during movement.`;
            if (this.hasArmedWatches()) protectionAbort = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: j, reason};
            throw new Error(reason);
          }
          if (medians[j].voltage_count >= 5 && Number.isFinite(health.maxVoltage) && medians[j].voltage_med > health.maxVoltage + 0.3) {
            this.voltageUnsafe = true;
            this.tuningUnsafe = true;
            const reason = `${JOINTS[j]} supply median ${medians[j].voltage_med.toFixed(2)}V exceeded ${health.maxVoltage.toFixed(1)}V maximum during movement.`;
            if (this.hasArmedWatches()) protectionAbort = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: j, reason};
            throw new Error(reason);
          }
          const latestVolt = this.bus.feedback?.[j]?.voltage;
          if (Number.isFinite(health.maxVoltage) && Number.isFinite(latestVolt) && latestVolt > health.maxVoltage + 0.8) {
            this.voltageUnsafe = true;
            this.tuningUnsafe = true;
            const reason = `${JOINTS[j]} supply spiked to ${latestVolt.toFixed(2)}V (above ${health.maxVoltage.toFixed(1)}V maximum) during movement.`;
            if (this.hasArmedWatches()) protectionAbort = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: j, reason};
            throw new Error(reason);
          }
        }
        if (!recovery && droopBands) {
          for (const [j, spec] of Object.entries(certifiedIdleDroop)) {
            if (this.watches[j]?.state === "armed" || !Number.isInteger(this.current[j])) continue;
            const scale = this.scale(j);
            const maxErrTicks = Math.max(Math.abs(this.current[j] - spec.target_raw), Math.abs(this.current[j] - spec.expected_raw));
            const maxErrDeg = maxErrTicks * scale;
            const fromFreshTicks = Math.abs(this.current[j] - fresh[j]);
            const fromFreshDeg = fromFreshTicks * scale;
            if (maxErrDeg > .5 + 1e-9 && maxErrTicks <= spec.band_ticks && maxErrDeg <= spec.band_deg + 1e-9 &&
                fromFreshTicks <= spec.band_ticks && fromFreshDeg <= spec.band_deg + 1e-9) {
              this.watches[j] = {
                state: "armed",
                target_raw: spec.target_raw,
                expected_raw: spec.expected_raw,
                band_deg: spec.band_deg,
                band_ticks: spec.band_ticks,
                s_eff: Math.sign(this.current[j] - spec.target_raw) || 1,
                alerted: false,
              };
              newlyArmedIdle.add(j);
              this.resetWatchTimers([j]);
            }
          }
          const inactiveArmed = SERIAL_JOINTS.filter(j => !Object.hasOwn(targets, j) && this.watches[j]?.state === "armed");
          if (inactiveArmed.length) {
            const breaches = this.evaluateWatchProtection(inactiveArmed);
            if (breaches.length) {
              protectionAbort = {code: "SETTLE_WATCH_DROOP_EXCEEDED", joint: breaches[0].joint, reason: breaches[0].reason};
              throw new Error(breaches[0].reason);
            }
          }
        }
        const inactive = SERIAL_JOINTS.filter(joint => !Object.hasOwn(targets, joint));
        const samples = (reference, kind, tolerance) => inactive.map(joint => {
          const armed = droopBands && !recovery && this.watches[joint]?.state === "armed" ? this.watches[joint] : null;
          const watchMatches = ref => {
            if (!armed) return false;
            if (armed.target_raw === ref && (armed.expected_raw === undefined || armed.expected_raw === ref)) return true;
            if (!criteria.stationary_raw && !step && Number.isInteger(ref) &&
                Math.abs(ref - armed.target_raw) <= armed.band_ticks &&
                (armed.expected_raw === undefined || Math.abs(ref - armed.expected_raw) <= armed.band_ticks) &&
                Math.abs(this.current[joint] - armed.target_raw) <= armed.band_ticks &&
                (armed.expected_raw === undefined || Math.abs(this.current[joint] - armed.expected_raw) <= armed.band_ticks)) {
              return true;
            }
            return false;
          };
          const w = armed && (kind === "bench_start" ? watchMatches(stationaryRaw[joint]) : watchMatches(reference[joint])) ? armed : null;
          const tol = tolerance !== undefined && w ? Math.max(tolerance, w.band_deg) : tolerance;
          return {
            reference: kind,
            joint, actual_raw: this.current[joint], expected_raw: reference[joint],
            measured: this.units(joint, this.current[joint]), expected: this.units(joint, reference[joint]),
            error: Math.abs(this.current[joint] - reference[joint]) * this.scale(joint),
            tolerance: tol ?? (joint === "gripper" ? 3 : 2),
          };
        });
        const reviewed = samples(expected, "reviewed_start");
        const stationary = samples(stationaryRaw, intermediateReference ? "reviewed_intermediate_pose" : "saved_rest", Math.min(.5,toleranceUnits));
        this.motionTrace.push({elapsed_ms: now - start, actual_raw: {...this.current},
          command_start_raw:{...fresh}, targets_raw: {...targets}, goals: JSON.parse(JSON.stringify(this.motionGoals)),
          errors: Object.fromEntries(axes.map(({joint, target, scale}) => [joint, Math.abs(this.current[joint] - target) * scale])),
          reviewed_raw: {...expected},
          stationary_raw: {...stationaryRaw}, stationary_tolerance: criteria.stationary_raw ? toleranceUnits : undefined,
          stationary_errors: Object.fromEntries(stationary.map(({joint, error}) => [joint, error])),
          fresh_slack: {...certifiedFreshSlack},
          certified_idle_droop: Object.keys(certifiedIdleDroop),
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
        const fromFresh = samples(fresh, "bench_start", .5).filter(s => {
          if (fresh[s.joint] === stationaryRaw[s.joint]) return false;
          const sl = certifiedFreshSlack[s.joint];
          if (!sl) return true;
          const lo = fresh[s.joint] + sl[0], hi = fresh[s.joint] + sl[1];
          if (s.actual_raw >= lo && s.actual_raw <= hi) return false;
          const clampedRef = s.actual_raw < lo ? lo : hi;
          s.expected_raw = clampedRef;
          s.expected = this.units(s.joint, clampedRef);
          s.error = Math.abs(s.actual_raw - clampedRef) * this.scale(s.joint);
          return true;
        });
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
        const isWithinStrictOrBand = axis => {
          const err = Math.abs(axis.target - this.current[axis.joint]);
          if (progressing && err <= axis.tolerance) return true;
          const bt = droopBands && !recovery && droopBands[axis.joint] ? serialDroopTicks(axis.joint) : 0;
          return progressing && bt > 0 && err <= bt;
        };
        const anyOtherMakingProgress = axes.length > 1 && axes.some(other =>
          !isWithinStrictOrBand(other) && now - other.lastProgress < 3000);
        const allWithinStrictOrBand = progressing && axes.every(isWithinStrictOrBand);
        for (const axis of axes) {
          const {joint, before, target, tolerance, pathMargin} = axis;
          const current = this.current[joint], error = Math.abs(target - current);
          if (current < Math.min(before, target) - pathMargin || current > Math.max(before, target) + pathMargin) {
            throw new Error(`${JOINTS[joint]} left the reviewed movement path. Review the live pose.`);
          }
          if (error <= axis.creepRefError - SETTLE.creep_min_ticks) {
            axis.creepRefError = error;
            axis.creepRefAt = now;
            axis.bandedBaseDrive = undefined;
            axis.bandedDriveRising = false;
          }
          // C1-v4: axis.lastProgress resets ONLY on position progress toward target, NEVER on rising drive_med.
          if ((progressing && error <= tolerance) || error < axis.bestError) {
            axis.bestError = error;
            axis.lastProgress = now;
            axis.bandedBaseDrive = undefined;
            axis.bandedDriveRising = false;
          }
          // A low-effort integral correction can pause near its target. Keep
          // observing briefly, without widening arrival tolerance or retrying goals.
          const feedback = this.bus.feedback?.[joint];
          const med = medians[joint];
          const driveCheck = med.drive_count >= 5 ? med.drive_med : feedback?.drive_pct;
          const voltCheck = med.voltage_count >= 5 ? med.voltage_med : feedback?.voltage;
          const tempCheck = med.temp_count >= 5 ? med.temp_med : feedback?.temperature;
          const voltMin = this.healthProfile ? health.lowVoltage : 7;
          const voltMax = this.healthProfile?.maxVoltage ?? 8;
          const tempMax = this.healthProfile ? Math.min(50, health.hotCelsius - 5) : 50;
          const boundedSettling = !recovery && joint !== "gripper" && error * axis.scale <= 1.5 && now - start < 8000 &&
            feedback && now - feedback.sampled_at >= 0 && now - feedback.sampled_at <= 500 &&
            feedback.status === 0 && driveCheck >= 0 && driveCheck <= 30 &&
            feedback.current_mA >= 0 && feedback.current_mA < 800 &&
            voltCheck >= voltMin && voltCheck <= voltMax && tempCheck < tempMax;
          const waitingForSibling = anyOtherMakingProgress && isWithinStrictOrBand(axis) && error > tolerance &&
            now - axis.creepRefAt >= SETTLE.creep_window_ms && !axis.bandedDriveRising;
          const waitingForBand = allWithinStrictOrBand && !arrived && !recovery && Boolean(droopBands?.[joint]) &&
            error > tolerance && !axis.bandedDriveRising;
          if ((now - axis.lastProgress >= 3000 && !boundedSettling && !waitingForSibling && !waitingForBand) || now - start >= timeout) {
            if (recovery && !progressing) throw new Error(joint + ": recovery made no measured separating progress.");
            const hint = typeof explainMotionStop === "function" ? explainMotionStop({joint, errorUnits: error * axis.scale,
              summary: this.motionSummary[joint], motor: this.motorConfig?.motors?.[joint], profile: this.healthProfile}) : "";
            throw new Error(`${JOINTS[joint]} did not reach the target.${hint ? " " + hint : ""} Review the live pose before trying again.`);
          }
        }
        if (arrived) {
          settledSince ??= now;
          bandedSettledSince = undefined;
          for (const axis of axes) { axis.bandedBaseDrive = undefined; axis.bandedDriveRising = false; }
          const observedThrough = recovery ? recoveryState.watch.window.observed_through : window.observed_through;
          const holdSatisfied = holdMS === 0 ? observedThrough !== undefined : (observedThrough - settledSince >= holdMS);
          if (holdSatisfied) {
            if (recovery) recoveryState.watch.settled = true;
            for (const axis of axes) this.watches[axis.joint] = {state: "idle"};
            this.resetWatchTimers(axes.map(axis => axis.joint));
            return axes.map(({joint, before, target}) => ({joint, no_write:Boolean(guard.no_write), command_start_raw:{...fresh}, before: this.units(joint, before),
              measured: this.units(joint, this.current[joint]), target: this.units(joint, target)}));
          }
        } else {
          settledSince = undefined;
          const bandAxes = axes.filter(axis => {
            const bt = droopBands && !recovery && droopBands[axis.joint] ? serialDroopTicks(axis.joint) : 0;
            const err = Math.abs(axis.target - this.current[axis.joint]);
            return progressing && bt > 0 && err > axis.tolerance && err <= bt;
          });
          const minWaitMs = continuous ? 200 : SETTLE.min_wait_ms;
          const creepWindowMs = continuous ? 200 : SETTLE.creep_window_ms;
          const bandedHoldMs = continuous ? 80 : SETTLE.banded_hold_ms;
          const allStrictOrBand = progressing && axes.every(isWithinStrictOrBand) && bandAxes.length > 0;
          let bandReady = allStrictOrBand && now - start >= minWaitMs &&
            bandAxes.every(axis => now - axis.creepRefAt >= creepWindowMs) &&
            (!continuous || bandAxes.every(axis => Math.sign(axis.target - axis.before) * (this.current[axis.joint] - axis.before) > 0));
          if (bandReady) {
            for (const axis of bandAxes) {
              const fb = this.bus.feedback?.[axis.joint];
              const hist = this.telemetryHistory[axis.joint].drive_pct;
              if (continuous && (!fb || fb.status !== 0 || hist.length === 0)) {
                bandReady = false;
                break;
              }
              if (hist.length > 0) {
                const driveMed = medians[axis.joint].drive_count >= 5 ? medians[axis.joint].drive_med : serialMedian(hist);
                const motor = this.motorConfig?.motors?.[axis.joint];
                const cap = motor ? Math.min(motor.power_on_cap, motor.active_cap) / 10 : 100;
                const overloadPct = Math.min(60, Math.max(20, cap - health.capMarginPercent));
                axis.bandedBaseDrive ??= driveMed;
                axis.bandedDriveRising = driveMed >= overloadPct || driveMed - axis.bandedBaseDrive > SETTLE.drive_rise_pct;
                if (axis.bandedDriveRising) {
                  bandReady = false;
                  break;
                }
              }
            }
          }
          if (bandReady) {
            if (bandedSettledSince === undefined) {
              bandedSettledSince = now;
              for (const axis of bandAxes) axis.bandedFirstObserved = window.observed_through;
            }
            const hasSecondSample = !continuous || bandAxes.every(axis => window.observed_through > axis.bandedFirstObserved);
            if (hasSecondSample && window.observed_through - bandedSettledSince >= bandedHoldMs) {
              for (const axis of axes) {
                const err = Math.abs(axis.target - this.current[axis.joint]);
                if (err <= axis.tolerance) {
                  this.watches[axis.joint] = {state: "idle"};
                } else {
                  this.watches[axis.joint] = {
                    state: "armed",
                    target_raw: axis.target,
                    expected_raw: axis.target,
                    band_deg: serialDroopDeg(axis.joint),
                    band_ticks: serialDroopTicks(axis.joint),
                    s_eff: Math.sign(this.current[axis.joint] - axis.target),
                    alerted: false,
                  };
                }
                this.resetWatchTimers([axis.joint]);
              }
              return axes.map(({joint, before, target}) => ({joint, no_write:Boolean(guard.no_write), command_start_raw:{...fresh}, before: this.units(joint, before),
                measured: this.units(joint, this.current[joint]), target: this.units(joint, target)}));
            }
          } else {
            bandedSettledSince = undefined;
            if (!allStrictOrBand) {
              for (const axis of axes) { axis.bandedBaseDrive = undefined; axis.bandedDriveRising = false; }
            }
          }
        }
        await serialDelay(continuous ? 20 : 50);
      }
    } catch (error) {
      this.recordDriveFeedback(this.activeJoints);
      const watch = recoveryState.watch;
      this.recordMotionFailure(error, !issued && watch?.issued ? {[watch.joint]:watch.target} : targets);
      error.message += ` ${this.driveFailureDetails(targets, this.motionFailure.actual_raw)}.`;
      this.stopped = true;
      recoveryState.watch = undefined;
      const farOrMoving = SERIAL_JOINTS.filter(j => this.isMovingOrFar(j, issued ? targets : {}));
      const armedAll = protectionAbort ? this.armedWatchJoints() : [];
      const freezeJoints = [...new Set([
        ...(issued ? Object.keys(targets) : watch?.issued ? [watch.joint] : []),
        ...farOrMoving,
        ...armedAll,
        ...newlyArmedIdle,
      ])];
      if (protectionAbort) {
        let cleaned = false;
        const cutoff = " Keep the arm supported and use the power cutoff if motion continues.";
        try {
          let scanErr = null;
          try {
            this.current = await this.bus.positions({allowFaults: true});
            this.pushTelemetrySamples(SERIAL_JOINTS);
            if (this.motionFailure) {
              this.motionFailure.abort_hold_raw = {...this.current};
              this.motionFailure.abort_read_at = performance.now();
            }
          } catch (e) {
            scanErr = e instanceof Error ? e : new Error(String(e));
          }
          const sinkRaw = {...this.current, ...(scanErr?.incomplete_scan?.actual_raw ?? {})};
          const holdErr = await this.freezeHealthyWatches(freezeJoints, sinkRaw);
          let globalFault = null;
          if (!scanErr) {
            for (const j of SERIAL_JOINTS) {
              const st = this.bus.feedback?.[j]?.status ?? 0;
              if (st !== 0) {
                globalFault = `${JOINTS[j] ?? j} reported status 0x${st.toString(16)}.`;
                break;
              }
            }
            if (!globalFault) {
              try {
                this.validatePositions(sinkRaw);
                const poseBound = this.bench?.pose?.(sinkRaw);
                if (poseBound && !poseBound.valid) {
                  globalFault = `Tabletop clearance lost: ${poseBound.reasons?.join(", ") || "invalid pose"}.`;
                }
              } catch (e) {
                globalFault = String(e.message ?? e);
              }
            }
          }
          const unverified = Boolean(scanErr || holdErr || globalFault);
          if (unverified) this.invalidateHold();
          this.resetWatchTimers();
          for (const j of freezeJoints) {
            this.watches[j] = {state: unverified ? "faulted" : "idle", alerted: true};
          }
          const detail = scanErr ? ` Watch freeze scan failed: ${scanErr.message}.`
            : globalFault ? ` Watch freeze detected fault: ${globalFault}`
              : holdErr ? ` Watch freeze failed: ${holdErr.message}` : "";
          this.watchAlert = {
            code: protectionAbort.code,
            joint: protectionAbort.joint,
            message: protectionAbort.reason + detail + (unverified ? cutoff : ""),
            at: Date.now(),
          };
          if (unverified) error.message += `${detail}${cutoff}`;
          cleaned = true;
        } finally {
          if (!cleaned) {
            this.invalidateHold();
            this.resetWatchTimers();
            for (const j of freezeJoints) this.watches[j] = {state: "faulted", alerted: true};
            this.watchAlert ??= {
              code: protectionAbort.code,
              joint: protectionAbort.joint,
              message: protectionAbort.reason + cutoff,
              at: Date.now(),
            };
          }
        }
      } else {
        let holdOk = true;
        try {
          await this.holdAfterFailure(freezeJoints, error);
        } catch (holdErr) {
          holdOk = false;
          this.invalidateHold();
          throw holdErr;
        } finally {
          for (const j of freezeJoints) this.watches[j] = {state: holdOk ? "idle" : "faulted"};
          this.resetWatchTimers(freezeJoints);
        }
      }
      throw error;
    } finally {
      this.moving = false;
      this.activeJoints = undefined;
    }
  }

  async close() {
    this.clearWatches("idle", {clearAlert: true});
    try {
      if (this.holding || this.holdUnverified) await this.bus.write(SERIAL_REG.torque, Object.fromEntries(SERIAL_JOINTS.map(joint => [joint, 0])), 1);
    } finally {
      await this.bus.close();
    }
  }
}
