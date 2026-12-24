"use strict";

// Official LeKiwi 3-wheel omni kinematics, Feetech STS3215 sign-magnitude
// velocity encoding, browser Gamepad/keyboard teleop mixer, and BrowserBase
// hardware controller. Zero DOM dependency.

const LEKIWI_WHEEL_ANGLES_RAD = Object.freeze([240, 0, 120].map(deg => (deg - 90) * Math.PI / 180));
const LEKIWI_STEPS_PER_DEG = 4096 / 360;
const LEKIWI_REG = Object.freeze({
  model: 3,
  id: 5,
  mode: 33,
  torque: 40,
  goalVelocity: 46,
  lock: 55,
  position: 56,
  presentVelocity: 58,
});
const leKiwiDelay = ms => new Promise(resolve => setTimeout(resolve, ms));
const LEKIWI_SPEED_TIERS = Object.freeze({
  slow: 0.35,
  medium: 0.65,
  fast: 1.0,
});
const LEKIWI_BENCH_JOG_MAX_RAW = 1200;

function encodeStsSignMagnitude(value, signBit = 15) {
  const maxMag = (1 << signBit) - 1;
  const rounded = Number.isFinite(value) ? Math.round(value) : 0;
  const mag = Math.min(maxMag, Math.abs(rounded));
  if (mag === 0) return 0;
  return rounded < 0 ? ((1 << signBit) | mag) : mag;
}

function decodeStsSignMagnitude(wordValue, signBit = 15) {
  const mask = (1 << signBit) - 1;
  const mag = wordValue & mask;
  if (mag === 0) return 0;
  return (wordValue & (1 << signBit)) ? -mag : mag;
}

function leKiwiWheelMatrix(baseRadiusM) {
  return LEKIWI_WHEEL_ANGLES_RAD.map(a => [Math.cos(a), Math.sin(a), baseRadiusM]);
}

function invert3x3(m) {
  const [a, b, c] = m[0], [d, e, f] = m[1], [g, h, i] = m[2];
  const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
  const D = -(b * i - c * h), E = a * i - c * g, F = -(a * h - b * g);
  const G = b * f - c * e, H = -(a * f - c * d), I = a * e - b * d;
  const det = a * A + b * B + c * C;
  if (!Number.isFinite(det) || Math.abs(det) < 1e-12) throw new Error("Degenerate omni-wheel geometry.");
  return [
    [A / det, D / det, G / det],
    [B / det, E / det, H / det],
    [C / det, F / det, I / det],
  ];
}

function leKiwiChassisParams(chassis) {
  const wheelRadiusM = (chassis?.wheel_radius_mm ?? 50) / 1000;
  const baseRadiusM = (chassis?.base_radius_mm ?? 125) / 1000;
  const maxRaw = chassis?.max_wheel_raw ?? 3000;
  const dirs = {
    left: chassis?.wheel_directions?.left === -1 ? -1 : 1,
    back: chassis?.wheel_directions?.back === -1 ? -1 : 1,
    right: chassis?.wheel_directions?.right === -1 ? -1 : 1,
  };
  return {wheelRadiusM, baseRadiusM, maxRaw, dirs};
}

function leKiwiBodyToWheelRaw(xMps, yMps, thetaDegps, chassis) {
  const {wheelRadiusM, baseRadiusM, maxRaw, dirs} = leKiwiChassisParams(chassis);
  const x = Number.isFinite(xMps) ? xMps : 0;
  const y = Number.isFinite(yMps) ? yMps : 0;
  const thetaRad = (Number.isFinite(thetaDegps) ? thetaDegps : 0) * (Math.PI / 180);
  const m = leKiwiWheelMatrix(baseRadiusM);
  let wheelDegps = m.map(([mx, my, mt]) => {
    const linear = mx * x + my * y + mt * thetaRad;
    return (linear / wheelRadiusM) * (180 / Math.PI);
  });
  const maxComputed = Math.max(...wheelDegps.map(d => Math.abs(d) * LEKIWI_STEPS_PER_DEG));
  if (maxComputed > maxRaw && maxComputed > 0) {
    const scale = maxRaw / maxComputed;
    wheelDegps = wheelDegps.map(d => d * scale);
  }
  const toRaw = (degps, dir) => {
    const signed = Math.round(degps * LEKIWI_STEPS_PER_DEG) * dir;
    return Math.max(-32767, Math.min(32767, signed === 0 ? 0 : signed));
  };
  return {
    left: toRaw(wheelDegps[0], dirs.left),
    back: toRaw(wheelDegps[1], dirs.back),
    right: toRaw(wheelDegps[2], dirs.right),
  };
}

function leKiwiWheelRawToBody(wheelRaw, chassis) {
  const {wheelRadiusM, baseRadiusM, dirs} = leKiwiChassisParams(chassis);
  const keys = ["left", "back", "right"];
  const wheelLinear = keys.map(k => {
    const raw = (Number.isFinite(wheelRaw?.[k]) ? wheelRaw[k] : 0) * dirs[k];
    const degps = raw / LEKIWI_STEPS_PER_DEG;
    return (degps * Math.PI / 180) * wheelRadiusM;
  });
  const inv = invert3x3(leKiwiWheelMatrix(baseRadiusM));
  const x = inv[0][0] * wheelLinear[0] + inv[0][1] * wheelLinear[1] + inv[0][2] * wheelLinear[2];
  const y = inv[1][0] * wheelLinear[0] + inv[1][1] * wheelLinear[1] + inv[1][2] * wheelLinear[2];
  const thetaRad = inv[2][0] * wheelLinear[0] + inv[2][1] * wheelLinear[1] + inv[2][2] * wheelLinear[2];
  return {
    x_mps: x,
    y_mps: y,
    theta_degps: thetaRad * (180 / Math.PI),
  };
}

function wrapStsEncoderDelta(curRaw, prevRaw) {
  if (!Number.isInteger(curRaw) || !Number.isInteger(prevRaw)) return 0;
  if (curRaw < 0 || curRaw > 4095 || prevRaw < 0 || prevRaw > 4095) return 0;
  let delta = (curRaw - prevRaw) % 4096;
  if (delta > 2047) delta -= 4096;
  else if (delta < -2048) delta += 4096;
  return delta;
}

function createLeKiwiFeedbackTracker() {
  return {
    lastSeqKey: "",
    lastReceivedAt: 0,
    prevPos: null,
    integratedTicks: {left: 0, back: 0, right: 0},
    bodyVel: {x_mps: 0, y_mps: 0, theta_degps: 0},
    wheelVelRaw: {left: 0, back: 0, right: 0},
    wheelRadps: [0, 0, 0],
  };
}

function stepLeKiwiFeedbackSim(simState, tracker, baseStatus, chassis, dt, now, watchdogMs = 500) {
  const order = ["left", "back", "right"];
  if (!baseStatus?.connected) {
    if (tracker) {
      tracker.lastSeqKey = "";
      tracker.lastReceivedAt = 0;
      tracker.prevPos = null;
      tracker.integratedTicks = {left: 0, back: 0, right: 0};
      tracker.bodyVel = {x_mps: 0, y_mps: 0, theta_degps: 0};
      tracker.wheelVelRaw = {left: 0, back: 0, right: 0};
      tracker.wheelRadps = [0, 0, 0];
    }
    return {
      live: false,
      stale: false,
      bodyVel: {x_mps: 0, y_mps: 0, theta_degps: 0},
      wheelVelRaw: {left: 0, back: 0, right: 0},
    };
  }
  const {dirs} = leKiwiChassisParams(chassis);
  const wheels = baseStatus.wheels ?? {};
  const hasWheels = order.some(w => wheels[w] && typeof wheels[w] === "object");
  const hasSeq = Number.isInteger(baseStatus.sample_seq) && baseStatus.sample_seq > 0;
  const seqKey = hasSeq
    ? `seq:${baseStatus.sample_seq}`
    : (hasWheels
      ? `ts:${order.map(w => `${wheels[w]?.sampled_at ?? ""}:${wheels[w]?.position_raw ?? ""}:${wheels[w]?.velocity_raw ?? ""}`).join("|")}`
      : "");

  if (seqKey && seqKey !== tracker.lastSeqKey) {
    const velRaw = {
      left: Number.isFinite(wheels.left?.velocity_raw) ? wheels.left.velocity_raw : 0,
      back: Number.isFinite(wheels.back?.velocity_raw) ? wheels.back.velocity_raw : 0,
      right: Number.isFinite(wheels.right?.velocity_raw) ? wheels.right.velocity_raw : 0,
    };
    const posRaw = {
      left: Number.isInteger(wheels.left?.position_raw) ? wheels.left.position_raw : null,
      back: Number.isInteger(wheels.back?.position_raw) ? wheels.back.position_raw : null,
      right: Number.isInteger(wheels.right?.position_raw) ? wheels.right.position_raw : null,
    };
    const bodyVel = baseStatus.body_vel && Number.isFinite(baseStatus.body_vel.x_mps) &&
      Number.isFinite(baseStatus.body_vel.y_mps) && Number.isFinite(baseStatus.body_vel.theta_degps)
      ? {x_mps: baseStatus.body_vel.x_mps, y_mps: baseStatus.body_vel.y_mps, theta_degps: baseStatus.body_vel.theta_degps}
      : leKiwiWheelRawToBody(velRaw, chassis);
    const wheelRadps = order.map(w => ((velRaw[w] * dirs[w]) / LEKIWI_STEPS_PER_DEG) * (Math.PI / 180));

    if (tracker.prevPos !== null) {
      const dTicks = {};
      let hasValidDelta = false;
      let hasMoved = false;
      let hasIntegrated = false;
      for (const w of order) {
        const pairValid = tracker.prevPos[w] !== null && posRaw[w] !== null;
        const d = pairValid ? wrapStsEncoderDelta(posRaw[w], tracker.prevPos[w]) : 0;
        dTicks[w] = d;
        if (pairValid) hasValidDelta = true;
        if (d !== 0) hasMoved = true;
        if (pairValid && Math.abs(tracker.integratedTicks[w] ?? 0) > 1e-9) hasIntegrated = true;
      }
      if (hasValidDelta && (hasMoved || hasIntegrated)) {
        const residual = {};
        for (let i = 0; i < 3; i++) {
          const w = order[i];
          residual[w] = (tracker.prevPos[w] !== null && posRaw[w] !== null)
            ? (dTicks[w] - (tracker.integratedTicks[w] ?? 0))
            : 0;
          simState.wheelAngles[i] += ((residual[w] * dirs[w]) / LEKIWI_STEPS_PER_DEG) * (Math.PI / 180);
        }
        const disp = leKiwiWheelRawToBody(residual, chassis);
        const c = Math.cos(simState.yaw), s = Math.sin(simState.yaw);
        simState.x = Math.max(-1.0, Math.min(1.0, simState.x + disp.x_mps * c - disp.y_mps * s));
        simState.y = Math.max(-1.0, Math.min(1.0, simState.y + disp.x_mps * s + disp.y_mps * c));
        simState.yaw += disp.theta_degps * (Math.PI / 180);
      }
    }
    tracker.prevPos = posRaw;
    tracker.integratedTicks = {left: 0, back: 0, right: 0};
    tracker.bodyVel = bodyVel;
    tracker.wheelVelRaw = velRaw;
    tracker.wheelRadps = wheelRadps;
    tracker.lastSeqKey = seqKey;
    tracker.lastReceivedAt = (Number.isFinite(baseStatus.last_sample_at) && baseStatus.last_sample_at > 0)
      ? baseStatus.last_sample_at
      : (Number.isFinite(now) ? now : 0);
  }

  const freshMs = Math.max(1200, (Number.isFinite(watchdogMs) ? watchdogMs : 500) * 2.5);
  const hasSample = tracker.lastReceivedAt > 0 || tracker.lastSeqKey !== "";
  const stale = hasSample && Number.isFinite(now) && now - tracker.lastReceivedAt > freshMs;
  if (stale) {
    tracker.bodyVel = {x_mps: 0, y_mps: 0, theta_degps: 0};
    tracker.wheelVelRaw = {left: 0, back: 0, right: 0};
    tracker.wheelRadps = [0, 0, 0];
  } else if (dt > 0 && hasSample) {
    const c = Math.cos(simState.yaw), s = Math.sin(simState.yaw);
    simState.x = Math.max(-1.0, Math.min(1.0, simState.x + (tracker.bodyVel.x_mps * c - tracker.bodyVel.y_mps * s) * dt));
    simState.y = Math.max(-1.0, Math.min(1.0, simState.y + (tracker.bodyVel.x_mps * s + tracker.bodyVel.y_mps * c) * dt));
    simState.yaw += tracker.bodyVel.theta_degps * (Math.PI / 180) * dt;
    for (let i = 0; i < 3; i++) {
      const w = order[i];
      simState.wheelAngles[i] += tracker.wheelRadps[i] * dt;
      tracker.integratedTicks[w] = (tracker.integratedTicks[w] ?? 0) + tracker.wheelVelRaw[w] * dt;
    }
  }
  return {
    live: hasSample && !stale,
    stale,
    bodyVel: {...tracker.bodyVel},
    wheelVelRaw: {...tracker.wheelVelRaw},
  };
}

function applyDeadzone(value, deadzone) {
  if (!Number.isFinite(value)) return 0;
  const dz = Math.max(0, Math.min(0.45, Number.isFinite(deadzone) ? deadzone : 0.15));
  const abs = Math.abs(value);
  if (abs <= dz) return 0;
  const scaled = (abs - dz) / (1 - dz);
  return Math.sign(value) * Math.min(1, scaled);
}

function createLeKiwiTeleopMixer(buildGetter) {
  let hadGamepad = false;
  return {
    compute({keys = new Set(), gamepad = null, speedTier = "medium", pad = null} = {}) {
      const build = typeof buildGetter === "function" ? buildGetter() : buildGetter;
      const chassis = build?.chassis ?? {};
      const conn = build?.connection ?? {};
      const scale = Object.hasOwn(LEKIWI_SPEED_TIERS, speedTier) ? LEKIWI_SPEED_TIERS[speedTier] : LEKIWI_SPEED_TIERS.medium;
      const maxLin = (chassis.max_linear_mps ?? 0.35) * scale;
      const maxAng = (chassis.max_angular_degps ?? 90) * scale;
      const allowGamepad = conn.controller !== "keyboard_only";

      const isConnected = Boolean(allowGamepad && gamepad && gamepad.connected !== false && Array.isArray(gamepad.axes));
      const disconnected = hadGamepad && !isConnected && allowGamepad;
      hadGamepad = isConnected;
      if (disconnected) {
        return {
          x_mps: 0, y_mps: 0, theta_degps: 0,
          source: "gamepad_disconnected",
          active: false, stopRequested: true, disconnected: true,
          axes: {lx: 0, ly: 0, rx: 0},
        };
      }

      if (keys.has("Escape") || keys.has("Space")) {
        return {
          x_mps: 0, y_mps: 0, theta_degps: 0,
          source: "keyboard_stop", active: false, stopRequested: true, disconnected: false,
          axes: {lx: 0, ly: 0, rx: 0},
        };
      }

      let gx = 0, gy = 0, gt = 0, gpStop = false;
      if (isConnected) {
        const dz = conn.deadzone ?? 0.15;
        // Standard mapping / common PS2-to-USB adapters:
        // Left stick Y (axis 1, up = -1) -> forward (+x)
        // Left stick X (axis 0, left = -1) -> strafe left (+y)
        // Right stick X (axis 2, left = -1) -> rotate CCW (+theta)
        const rawLx = gamepad.axes[0] ?? 0;
        const rawLy = gamepad.axes[1] ?? 0;
        const rawRx = gamepad.axes[2] ?? 0;
        gx = -applyDeadzone(rawLy, dz);
        gy = -applyDeadzone(rawLx, dz);
        gt = -applyDeadzone(rawRx, dz);
        // Stop button: B / Circle (button 1) or Start (button 9)
        gpStop = Boolean(gamepad.buttons?.[1]?.pressed || gamepad.buttons?.[9]?.pressed);
        if (gpStop) {
          return {
            x_mps: 0, y_mps: 0, theta_degps: 0,
            source: "gamepad_stop", active: false, stopRequested: true, disconnected: false,
            axes: {lx: -gy, ly: -gx, rx: -gt},
          };
        }
      }

      const kx = (keys.has("KeyW") || keys.has("ArrowUp") ? 1 : 0) - (keys.has("KeyS") || keys.has("ArrowDown") ? 1 : 0);
      const ky = (keys.has("KeyA") || keys.has("ArrowLeft") ? 1 : 0) - (keys.has("KeyD") || keys.has("ArrowRight") ? 1 : 0);
      const kt = (keys.has("KeyQ") ? 1 : 0) - (keys.has("KeyE") ? 1 : 0);

      const px = Number.isFinite(pad?.x) ? pad.x : 0;
      const py = Number.isFinite(pad?.y) ? pad.y : 0;
      const pt = Number.isFinite(pad?.theta) ? pad.theta : 0;

      let source = "idle", nx = 0, ny = 0, nt = 0;
      if (px !== 0 || py !== 0 || pt !== 0) {
        source = "pad"; nx = px; ny = py; nt = pt;
      } else if (kx !== 0 || ky !== 0 || kt !== 0) {
        source = "keyboard"; nx = kx; ny = ky; nt = kt;
      } else if (gx !== 0 || gy !== 0 || gt !== 0) {
        source = "gamepad"; nx = gx; ny = gy; nt = gt;
      }

      const linMag = Math.hypot(nx, ny);
      if (linMag > 1) { nx /= linMag; ny /= linMag; }
      nt = Math.max(-1, Math.min(1, nt));

      const x_mps = nx * maxLin;
      const y_mps = ny * maxLin;
      const theta_degps = nt * maxAng;
      return {
        x_mps, y_mps, theta_degps,
        source,
        active: x_mps !== 0 || y_mps !== 0 || theta_degps !== 0,
        stopRequested: false,
        disconnected: false,
        axes: {lx: -gy, ly: -gx, rx: -gt},
      };
    },
  };
}

class BrowserBase {
  constructor(bus, build, {sharedBus = false, canDrive = () => true, onStop} = {}) {
    this.bus = bus;
    this.build = JSON.parse(JSON.stringify(build));
    this.sharedBus = Boolean(sharedBus);
    this.canDrive = canDrive;
    this.onStop = onStop;
    this.connected = true;
    this.driving = false;
    this.torqueEnabled = false;
    this.anyTorqueEnabled = false;
    this.eepromUnsafe = false;
    this.needsVelocityMode = true;
    this.voltageUnsafe = false;
    this.voltageWarning = "";
    this.alert = null;
    this.lastStopReason = "";
    this.commanded = {x_mps: 0, y_mps: 0, theta_degps: 0};
    this.bodyVel = {x_mps: 0, y_mps: 0, theta_degps: 0};
    this.wheels = {};
    this.watchdogTimer = null;
    this.sampleSeq = 0;
    this.lastSampleAt = 0;
  }

  wheelEntries() {
    return ["left", "back", "right"].map(name => [name, this.build.chassis.wheel_ids[name]]);
  }

  async readWheelFeedback(id) {
    if (typeof this.bus.readFeedbackById === "function") {
      return this.bus.readFeedbackById(id);
    }
    const data = await this.bus.read(id, LEKIWI_REG.position, 15);
    const pos = data[0] | (data[1] << 8);
    const speedWord = data[2] | (data[3] << 8);
    const load = data[4] | (data[5] << 8);
    const curWord = data[13] | (data[14] << 8);
    return {
      sampled_at: performance.now(),
      position_raw: pos,
      speed_raw: speedWord,
      velocity_raw: decodeStsSignMagnitude(speedWord, 15),
      drive_pct: (load & 1023) / 10,
      voltage: data[6] / 10,
      temperature: data[7],
      status: data[9],
      moving: data[10],
      current_mA: curWord * 6.5,
    };
  }

  async writeById(reg, pairs, bytes, options = {}) {
    if (typeof this.bus.writeById === "function") {
      return this.bus.writeById(reg, pairs, bytes, options);
    }
    throw new Error("This serial adapter does not support ID-addressed writes.");
  }

  async writeVerifiedById(reg, pairs, bytes) {
    if (typeof this.bus.writeVerifiedById === "function") {
      return this.bus.writeVerifiedById(reg, pairs, bytes);
    }
    await this.writeById(reg, pairs, bytes);
    for (const [id, expected] of pairs) {
      const data = await this.bus.read(id, reg, bytes);
      const actual = bytes === 1 ? data[0] : (data[0] | (data[1] << 8));
      const mask = bytes === 1 ? 255 : 65535;
      if (actual !== (expected & mask)) throw new Error(`Wheel servo ${id} did not verify register ${reg}.`);
    }
  }

  clearWatchdog() {
    if (this.watchdogTimer !== null) {
      clearTimeout(this.watchdogTimer);
      this.watchdogTimer = null;
    }
  }

  armWatchdog() {
    this.clearWatchdog();
    const ms = this.build.connection?.watchdog_ms ?? 500;
    this.watchdogTimer = setTimeout(() => {
      this.watchdogTimer = null;
      if (this.driving) {
        this.stop("watchdog").catch(() => {});
      }
    }, ms);
  }

  evaluateRail(voltages) {
    const ch = this.build.chassis;
    if (!Array.isArray(voltages) || !voltages.length || !voltages.every(Number.isFinite)) {
      this.voltageUnsafe = true;
      this.voltageWarning = "Base supply voltage could not be read reliably. Check power and cabling.";
      return;
    }
    const minV = Math.min(...voltages);
    const maxV = Math.max(...voltages);
    if (maxV > ch.max_v + 0.3) {
      this.voltageUnsafe = true;
      this.voltageWarning = `Base supply reads ${maxV.toFixed(1)} V, above the configured ${ch.max_v.toFixed(1)} V limit. Disconnect power immediately.`;
      return;
    }
    if (minV < ch.idle_min_v) {
      this.voltageUnsafe = true;
      this.voltageWarning = `Base supply reads ${minV.toFixed(1)} V, below the configured ${ch.idle_min_v.toFixed(1)} V idle minimum. Check your ${ch.nominal_v.toFixed(1)} V power adapter.`;
      return;
    }
    this.voltageUnsafe = false;
    this.voltageWarning = "";
  }

  async inspect() {
    const wheels = {};
    const modes = [];
    const torques = [];
    const voltages = [];
    for (const [name, id] of this.wheelEntries()) {
      const modelBytes = await this.bus.read(id, LEKIWI_REG.model, 2);
      const model = modelBytes[0] | (modelBytes[1] << 8);
      if (model !== 777) throw new Error(`Wheel ${name} (ID ${id}) is not an STS3215 (model ${model}).`);
      const lock = (await this.bus.read(id, LEKIWI_REG.lock, 1))[0];
      if (lock !== 1) throw new Error(`Wheel ${name} (ID ${id}) EEPROM is unlocked. Power-cycle the base supply before reconnecting.`);
      const mode = (await this.bus.read(id, LEKIWI_REG.mode, 1))[0];
      const torque = (await this.bus.read(id, LEKIWI_REG.torque, 1))[0];
      const fb = await this.readWheelFeedback(id);
      modes.push(mode);
      torques.push(torque);
      voltages.push(fb.voltage);
      wheels[name] = {id, mode, torque, ...fb};
    }
    this.wheels = wheels;
    this.torqueEnabled = torques.every(t => t === 1);
    this.anyTorqueEnabled = torques.some(t => t === 1);
    this.needsVelocityMode = !modes.every(m => m === 1);
    this.bodyVel = leKiwiWheelRawToBody(
      Object.fromEntries(Object.entries(wheels).map(([k, v]) => [k, v.velocity_raw ?? 0])),
      this.build.chassis,
    );
    this.sampleSeq++;
    this.lastSampleAt = performance.now();
    this.evaluateRail(voltages);
    if (this.voltageUnsafe) this.alert = {code: "BASE_VOLTAGE_UNSAFE", message: this.voltageWarning, at: Date.now()};
    return this.snapshot();
  }

  async configureVelocityMode({confirmed = false} = {}) {
    if (!confirmed) throw new Error("Confirm switching all three wheel servos to velocity mode (Operating Mode 1) first.");
    if (!this.connected) throw new Error("Base is disconnected.");
    if (this.eepromUnsafe) throw new Error("EEPROM relock failed earlier; power-cycle the base supply before reconnecting.");
    if (this.voltageUnsafe) throw new Error(this.voltageWarning || "Base supply voltage does not match the build spec.");
    if (this.driving) await this.stop("configure_mode");

    const entries = this.wheelEntries();
    for (const [name, id] of entries) {
      const torque = (await this.bus.read(id, LEKIWI_REG.torque, 1))[0];
      if (torque !== 0) throw new Error(`Wheel ${name} (ID ${id}) torque must be off before changing Operating Mode.`);
    }
    let unlocked = false, primaryErr = null;
    try {
      unlocked = true;
      await this.writeVerifiedById(LEKIWI_REG.lock, entries.map(([, id]) => [id, 0]), 1);
      await this.writeVerifiedById(LEKIWI_REG.mode, entries.map(([, id]) => [id, 1]), 1);
    } catch (err) {
      primaryErr = err;
    } finally {
      if (unlocked) {
        try {
          await this.writeVerifiedById(LEKIWI_REG.lock, entries.map(([, id]) => [id, 1]), 1);
        } catch (relockErr) {
          this.eepromUnsafe = true;
          const msg = "EEPROM relock failed; power-cycle the base supply before enabling wheel torque.";
          this.alert = {code: "BASE_EEPROM_RELOCK_FAILED", message: msg, at: Date.now()};
          throw new Error(primaryErr ? `${primaryErr.message} ${msg}` : `${relockErr.message} ${msg}`, {cause: primaryErr ?? relockErr});
        }
      }
    }
    if (primaryErr) throw primaryErr;
    return this.inspect();
  }

  async drive({x_mps = 0, y_mps = 0, theta_degps = 0} = {}, {isStale} = {}) {
    const staleAbort = async (sendZero) => {
      this.clearWatchdog();
      this.driving = false;
      this.commanded = {x_mps: 0, y_mps: 0, theta_degps: 0};
      if (sendZero) {
        const zeroPairs = this.wheelEntries().map(([, id]) => [id, 0]);
        await this.writeById(LEKIWI_REG.goalVelocity, zeroPairs, 2, {urgent: true, kind: "base_stop"}).catch(() => {});
      }
      return {wheel_raw: {left: 0, back: 0, right: 0}, commanded: {...this.commanded}, driving: false, stale: true};
    };
    if (isStale?.()) return staleAbort(false);
    if (!this.connected) throw new Error("Base is disconnected.");
    if (this.eepromUnsafe) throw new Error("EEPROM relock failed earlier; power-cycle the base supply before driving.");
    if (this.voltageUnsafe) throw new Error(this.voltageWarning || "Base voltage safety check failed.");
    if (this.needsVelocityMode) throw new Error("Wheel servos are not all in velocity mode (Operating Mode 1). Configure velocity mode first.");
    if (!this.canDrive()) throw new Error("Stop arm movement before driving the LeKiwi base.");
    const raw = leKiwiBodyToWheelRaw(x_mps, y_mps, theta_degps, this.build.chassis);
    const nonZero = raw.left !== 0 || raw.back !== 0 || raw.right !== 0;
    const entries = this.wheelEntries();
    let enabledNow = false;
    if (nonZero && !this.torqueEnabled) {
      this.anyTorqueEnabled = true;
      await this.writeVerifiedById(LEKIWI_REG.torque, entries.map(([, id]) => [id, 1]), 1);
      this.torqueEnabled = true;
      enabledNow = true;
    }
    if (isStale?.()) return staleAbort(enabledNow);
    const pairs = entries.map(([name, id]) => [id, encodeStsSignMagnitude(raw[name], 15)]);
    await this.writeById(LEKIWI_REG.goalVelocity, pairs, 2, {isStale, kind: "base_drive"});
    if (isStale?.()) return staleAbort(nonZero);
    this.commanded = {x_mps, y_mps, theta_degps};
    this.driving = nonZero;
    if (nonZero) this.armWatchdog();
    else this.clearWatchdog();
    return {wheel_raw: raw, commanded: {...this.commanded}, driving: this.driving};
  }

  async jogWheel({wheel, speed_raw = 0} = {}, {isStale} = {}) {
    if (!["left", "back", "right"].includes(wheel)) throw new Error("Choose left, back, or right wheel.");
    if (!Number.isFinite(speed_raw)) throw new Error("Wheel test speed must be a finite number.");
    const staleAbort = async (sendZero) => {
      this.clearWatchdog();
      this.driving = false;
      this.commanded = {x_mps: 0, y_mps: 0, theta_degps: 0};
      if (sendZero) {
        const zeroPairs = this.wheelEntries().map(([, id]) => [id, 0]);
        await this.writeById(LEKIWI_REG.goalVelocity, zeroPairs, 2, {urgent: true, kind: "base_stop"}).catch(() => {});
      }
      return {wheel, wheel_raw: {left: 0, back: 0, right: 0}, driving: false, stale: true};
    };
    if (isStale?.()) return staleAbort(false);
    if (!this.connected) throw new Error("Base is disconnected.");
    if (this.eepromUnsafe) throw new Error("EEPROM relock failed earlier; power-cycle the base supply before driving.");
    if (this.voltageUnsafe) throw new Error(this.voltageWarning || "Base voltage safety check failed.");
    if (this.needsVelocityMode) throw new Error("Wheel servos are not all in velocity mode (Operating Mode 1). Configure velocity mode first.");
    if (!this.canDrive()) throw new Error("Stop arm movement before testing a LeKiwi wheel.");
    const cap = Math.min(LEKIWI_BENCH_JOG_MAX_RAW, Math.max(200, Math.abs(this.build.chassis.max_wheel_raw ?? 3000)));
    const clamped = Math.max(-cap, Math.min(cap, Math.round(speed_raw)));
    const dir = this.build.chassis.wheel_directions?.[wheel] === -1 ? -1 : 1;
    const raw = {left: 0, back: 0, right: 0};
    raw[wheel] = clamped * dir;
    const nonZero = raw[wheel] !== 0;
    const entries = this.wheelEntries();
    let enabledNow = false;
    if (nonZero && !this.torqueEnabled) {
      this.anyTorqueEnabled = true;
      await this.writeVerifiedById(LEKIWI_REG.torque, entries.map(([, id]) => [id, 1]), 1);
      this.torqueEnabled = true;
      enabledNow = true;
    }
    if (isStale?.()) return staleAbort(enabledNow);
    const pairs = entries.map(([name, id]) => [id, encodeStsSignMagnitude(raw[name], 15)]);
    await this.writeById(LEKIWI_REG.goalVelocity, pairs, 2, {isStale, kind: "base_drive"});
    if (isStale?.()) return staleAbort(nonZero);
    this.commanded = {x_mps: 0, y_mps: 0, theta_degps: 0};
    this.driving = nonZero;
    if (nonZero) this.armWatchdog();
    else this.clearWatchdog();
    return {wheel, wheel_raw: raw, driving: this.driving};
  }

  async stop(reason = "stop") {
    this.clearWatchdog();
    this.commanded = {x_mps: 0, y_mps: 0, theta_degps: 0};
    this.driving = false;
    this.lastStopReason = reason;
    if (!this.connected || this.bus?.failure) {
      this.onStop?.(reason);
      return this.snapshot();
    }
    const pairs = this.wheelEntries().map(([, id]) => [id, 0]);
    let lastErr = null;
    for (let attempt = 0; attempt < 3; attempt++) {
      try {
        await this.writeById(LEKIWI_REG.goalVelocity, pairs, 2, {urgent: true, kind: "base_stop"});
        lastErr = null;
        break;
      } catch (err) {
        lastErr = err;
        if (this.bus?.failure) break;
      }
    }
    this.onStop?.(reason);
    if (lastErr) {
      this.alert = {code: "BASE_STOP_FAILED", message: `Could not confirm base zero-velocity stop: ${lastErr.message}. Use the power cutoff if wheels continue turning.`, at: Date.now()};
    }
    return this.snapshot();
  }

  async releaseTorque() {
    await this.stop("release_torque");
    const entries = this.wheelEntries();
    await this.writeVerifiedById(LEKIWI_REG.torque, entries.map(([, id]) => [id, 0]), 1);
    this.torqueEnabled = false;
    this.anyTorqueEnabled = false;
    return this.snapshot();
  }

  async pollTelemetry() {
    if (!this.connected) return this.snapshot();
    const ch = this.build.chassis;
    const wheels = {};
    let faultMessage = "";
    for (const [name, id] of this.wheelEntries()) {
      const fb = await this.readWheelFeedback(id);
      wheels[name] = {...(this.wheels[name] ?? {id, mode: 1, torque: this.torqueEnabled ? 1 : 0}), ...fb};
      if (fb.status && !faultMessage) faultMessage = `Wheel ${name} (ID ${id}) reported status 0x${fb.status.toString(16)}.`;
      if (!Number.isFinite(fb.voltage)) {
        this.voltageUnsafe = true;
        this.voltageWarning = `Wheel ${name} voltage reading is missing or invalid.`;
        if (!faultMessage) faultMessage = this.voltageWarning;
      } else if (fb.voltage > ch.max_v + 0.3) {
        this.voltageUnsafe = true;
        this.voltageWarning = `Base supply reads ${fb.voltage.toFixed(1)} V, above ${ch.max_v.toFixed(1)} V maximum.`;
        if (!faultMessage) faultMessage = this.voltageWarning;
      } else if (!this.driving && fb.voltage < ch.idle_min_v) {
        this.voltageUnsafe = true;
        this.voltageWarning = `Base supply reads ${fb.voltage.toFixed(1)} V while idle (below ${ch.idle_min_v.toFixed(1)} V).`;
        if (!faultMessage) faultMessage = this.voltageWarning;
      } else if (this.driving && fb.voltage < ch.load_min_v && !faultMessage) {
        faultMessage = `Base supply sagged to ${fb.voltage.toFixed(1)} V under load (below ${ch.load_min_v.toFixed(1)} V).`;
      }
      if (fb.temperature >= ch.hot_c && !faultMessage) {
        faultMessage = `Wheel ${name} reached ${fb.temperature}°C (limit ${ch.hot_c}°C).`;
      }
    }
    this.wheels = wheels;
    this.bodyVel = leKiwiWheelRawToBody(
      Object.fromEntries(Object.entries(wheels).map(([k, v]) => [k, v.velocity_raw ?? 0])),
      ch,
    );
    this.sampleSeq++;
    this.lastSampleAt = performance.now();
    if (faultMessage) {
      this.alert = {code: "BASE_FAULT_STOP", message: faultMessage, at: Date.now()};
      if (this.driving) await this.stop("fault");
    }
    return this.snapshot();
  }

  async disconnect() {
    if (!this.connected) return;
    try { await this.stop("disconnect"); } catch { /* Best effort zero velocity before closing. */ }
    if ((this.torqueEnabled || this.anyTorqueEnabled) && !this.bus?.failure) {
      try { await this.writeVerifiedById(LEKIWI_REG.torque, this.wheelEntries().map(([, id]) => [id, 0]), 1); }
      catch { /* Power-cycle/cutoff guidance handles failed release. */ }
      this.torqueEnabled = false;
      this.anyTorqueEnabled = false;
    }
    this.connected = false;
    if (!this.sharedBus && this.bus && typeof this.bus.close === "function") {
      await this.bus.close().catch(() => {});
    }
  }

  snapshot() {
    return JSON.parse(JSON.stringify({
      connected: this.connected,
      shared_bus: this.sharedBus,
      standalone: !this.sharedBus && this.build.connection?.topology === "single_usb",
      driving: this.driving,
      torque_enabled: this.torqueEnabled,
      needs_velocity_mode: this.needsVelocityMode,
      voltage_unsafe: this.voltageUnsafe,
      voltage_warning: this.voltageWarning,
      wheels: this.wheels,
      body_vel: this.bodyVel,
      commanded: this.commanded,
      sample_seq: this.sampleSeq,
      last_sample_at: this.lastSampleAt,
      alert: this.alert,
      last_stop_reason: this.lastStopReason,
    }));
  }
}

async function scanLeKiwiBus(bus, {maxId = 20, extraIds = []} = {}) {
  const ids = new Set();
  for (let i = 1; i <= maxId; i++) ids.add(i);
  for (const id of extraIds) {
    if (Number.isInteger(id) && id >= 1 && id <= 253) ids.add(id);
  }
  const sortedIds = [...ids].sort((a, b) => a - b);
  const servos = [];
  const collisions = [];
  for (const id of sortedIds) {
    const probe = await bus.probeRead(id, LEKIWI_REG.model, 2, 40);
    if (!probe.ok) {
      if (probe.collision && !collisions.includes(id)) collisions.push(id);
      if (probe.status !== undefined) {
        servos.push({
          id,
          model: null,
          mode: null,
          torque: null,
          lock: null,
          voltage: null,
          temperature: null,
          status: probe.status,
          velocity_raw: null,
        });
      }
      continue;
    }
    const model = probe.data[0] | (probe.data[1] << 8);
    const modeP = await bus.probeRead(id, LEKIWI_REG.mode, 1, 50);
    const torqueP = await bus.probeRead(id, LEKIWI_REG.torque, 1, 50);
    const lockP = await bus.probeRead(id, LEKIWI_REG.lock, 1, 50);
    const fbP = await bus.probeRead(id, LEKIWI_REG.position, 15, 50);
    if (modeP.collision || torqueP.collision || lockP.collision || fbP.collision) {
      if (!collisions.includes(id)) collisions.push(id);
    }
    const speedWord = fbP.ok ? (fbP.data[2] | (fbP.data[3] << 8)) : null;
    const status = fbP.ok
      ? (fbP.data[9] || modeP.status || torqueP.status || lockP.status || 0)
      : (fbP.status ?? modeP.status ?? torqueP.status ?? lockP.status ?? null);
    servos.push({
      id,
      model,
      mode: modeP.ok ? modeP.data[0] : null,
      torque: torqueP.ok ? torqueP.data[0] : null,
      lock: lockP.ok ? lockP.data[0] : null,
      voltage: fbP.ok ? fbP.data[6] / 10 : null,
      temperature: fbP.ok ? fbP.data[7] : null,
      status,
      velocity_raw: speedWord !== null ? decodeStsSignMagnitude(speedWord, 15) : null,
    });
  }
  return {servos, collisions};
}

async function provisionLeKiwiWheelServo(bus, build, {wheel, confirmed = false} = {}) {
  if (confirmed !== true) {
    throw new Error("Confirm only one wheel motor is plugged in before setting its ID.");
  }
  if (!["left", "back", "right"].includes(wheel)) {
    throw new Error("Choose left, back, or right wheel.");
  }
  const ch = build?.chassis;
  const targetId = ch?.wheel_ids?.[wheel];
  if (!Number.isInteger(targetId) || targetId < 1 || targetId > 253) {
    throw new Error(`Invalid target ID for ${wheel} wheel. Choose an integer from 1 to 253.`);
  }
  if (!Number.isFinite(ch?.idle_min_v) || !Number.isFinite(ch?.max_v) ||
      ch.idle_min_v < 4.5 || ch.max_v > 16 || ch.idle_min_v >= ch.max_v) {
    throw new Error("Chassis voltage bounds must satisfy 4.5 V <= idle min < max safe <= 16 V.");
  }
  const extraIds = Object.values(ch?.wheel_ids ?? {}).filter(id => Number.isInteger(id) && id >= 1 && id <= 253);
  const scanRangeLabel = extraIds.some(id => id > 20)
    ? `IDs 1–20 and configured wheel IDs (${[...new Set(extraIds)].sort((a, b) => a - b).join(", ")})`
    : "IDs 1–20";

  const scan = await scanLeKiwiBus(bus, {maxId: 20, extraIds});
  if (scan.collisions.length) {
    throw new Error(`Detected colliding responses on ID ${scan.collisions.join(", ")}. Unplug the other motors so ONLY ONE wheel motor is connected to the chassis USB adapter.`);
  }
  if (scan.servos.length === 0) {
    throw new Error(`No wheel motor responded on ${scanRangeLabel}. Check 12 V / chassis motor power, 3-pin cable, and USB port.`);
  }
  if (scan.servos.length > 1) {
    throw new Error(`Found ${scan.servos.length} motors (${scan.servos.map(s => "ID " + s.id + (s.status ? ` [status 0x${s.status.toString(16)}]` : "")).join(", ")}). Unplug all other motors so ONLY ONE wheel motor is connected before setting ID ${targetId}.`);
  }
  const cur = scan.servos[0];
  if (cur.model !== 777) {
    const detail = cur.status ? `reported status 0x${cur.status.toString(16)}` : `model ${cur.model}`;
    throw new Error(`Motor on ID ${cur.id} is not a healthy STS3215 (${detail}).`);
  }
  if (cur.status) {
    throw new Error(`Motor on ID ${cur.id} reported status 0x${cur.status.toString(16)}.`);
  }

  let validFb = 0;
  for (let i = 0; i < 10; i++) {
    const fb = await bus.probeRead(cur.id, LEKIWI_REG.position, 15, 50);
    if (!fb.ok) {
      throw new Error(`Intermittent or colliding feedback on ID ${cur.id} (${validFb}/10 clean reads). Make sure ONLY ONE wheel motor is plugged in and check the 3-pin cable.`);
    }
    const status = fb.data[9];
    if (status !== 0) {
      throw new Error(`Motor on ID ${cur.id} reported status 0x${status.toString(16)} during pre-check.`);
    }
    const volt = fb.data[6] / 10;
    if (!Number.isFinite(volt) || volt < ch.idle_min_v || volt > ch.max_v + 0.3) {
      throw new Error(`Supply voltage reads ${Number.isFinite(volt) ? volt.toFixed(1) + " V" : "invalid"}, outside configured ${ch.idle_min_v.toFixed(1)}–${(ch.max_v + 0.3).toFixed(1)} V range.`);
    }
    validFb++;
  }

  await bus.writeReg(cur.id, LEKIWI_REG.torque, 0, 1);
  await leKiwiDelay(25);
  const tqCheck = await bus.probeRead(cur.id, LEKIWI_REG.torque, 1, 50);
  if (!tqCheck.ok || tqCheck.data[0] !== 0) {
    throw new Error(`Could not verify torque off on ID ${cur.id}.`);
  }

  let unlocked = false;
  let modeWritten = false;
  let idChanged = false;
  let primaryErr = null;
  const mutationNote = () => {
    const parts = [];
    if (modeWritten) parts.push("mode=1 already written");
    if (idChanged) parts.push(`id=${targetId} already written`);
    return parts.length ? ` (${parts.join(", ")})` : "";
  };
  try {
    unlocked = true;
    await bus.writeReg(cur.id, LEKIWI_REG.lock, 0, 1);
    await leKiwiDelay(25);
    const lk0 = await bus.probeRead(cur.id, LEKIWI_REG.lock, 1, 50);
    if (!lk0.ok || lk0.data[0] !== 0) {
      throw new Error(`EEPROM unlock failed on ID ${cur.id}.`);
    }

    await bus.writeReg(cur.id, LEKIWI_REG.mode, 1, 1);
    await leKiwiDelay(25);
    const md1 = await bus.probeRead(cur.id, LEKIWI_REG.mode, 1, 50);
    if (!md1.ok || md1.data[0] !== 1) {
      throw new Error(`Operating Mode (velocity = 1) readback failed on ID ${cur.id}.`);
    }
    modeWritten = true;

    if (cur.id !== targetId) {
      await bus.writeReg(cur.id, LEKIWI_REG.id, targetId, 1);
      await leKiwiDelay(60);
      const mNew = await bus.probeRead(targetId, LEKIWI_REG.model, 2, 50);
      if (!mNew.ok || (mNew.data[0] | (mNew.data[1] << 8)) !== 777) {
        throw new Error(`New ID ${targetId} did not respond as STS3215 after write${mutationNote()}.`);
      }
      const mOld = await bus.probeRead(cur.id, LEKIWI_REG.model, 2, 40);
      if (mOld.ok || mOld.collision || mOld.status !== undefined) {
        throw new Error(`Old ID ${cur.id} still responded after setting ID ${targetId} (mode=1 already written; ID ${targetId} responded).`);
      }
      idChanged = true;
    }
  } catch (err) {
    primaryErr = err;
  } finally {
    if (unlocked) {
      let relockOk = false;
      const lockOne = async sid => {
        try {
          await bus.writeReg(sid, LEKIWI_REG.lock, 1, 1);
          await leKiwiDelay(25);
          const lk1 = await bus.probeRead(sid, LEKIWI_REG.lock, 1, 50);
          if (lk1.ok && lk1.data[0] === 1) return "locked";
          if (!lk1.ok && !lk1.collision && lk1.status === undefined) return "silent";
          return "failed";
        } catch {
          return "failed";
        }
      };
      if (idChanged || cur.id === targetId) {
        relockOk = (await lockOne(targetId)) === "locked";
      } else {
        const targetState = await lockOne(targetId);
        const oldState = await lockOne(cur.id);
        relockOk = targetState !== "failed" && oldState !== "failed" &&
          (targetState === "locked" || oldState === "locked");
      }
      if (!relockOk) {
        const msg = `EEPROM relock failed; power-cycle the chassis power supply before reconnecting${mutationNote()}.`;
        throw new Error(primaryErr ? `${primaryErr.message} ${msg}` : msg, {cause: primaryErr ?? undefined});
      }
    }
  }
  if (primaryErr) throw primaryErr;

  let lastVolt = null;
  let lastTemp = null;
  for (let i = 0; i < 5; i++) {
    const m = await bus.probeRead(targetId, LEKIWI_REG.model, 2, 50);
    const md = await bus.probeRead(targetId, LEKIWI_REG.mode, 1, 50);
    const tq = await bus.probeRead(targetId, LEKIWI_REG.torque, 1, 50);
    const lk = await bus.probeRead(targetId, LEKIWI_REG.lock, 1, 50);
    const fb = await bus.probeRead(targetId, LEKIWI_REG.position, 15, 50);
    const modelVal = m.ok ? (m.data[0] | (m.data[1] << 8)) : null;
    const volt = fb.ok ? fb.data[6] / 10 : NaN;
    if (modelVal !== 777 || !md.ok || md.data[0] !== 1 || !tq.ok || tq.data[0] !== 0 ||
        !lk.ok || lk.data[0] !== 1 || !fb.ok || fb.data[9] !== 0 ||
        !Number.isFinite(volt) || volt < ch.idle_min_v || volt > ch.max_v + 0.3) {
      throw new Error(`Final verification failed on ID ${targetId} (attempt ${i + 1}/5)${mutationNote()}. Power-cycle and scan again.`);
    }
    lastVolt = volt;
    lastTemp = fb.data[7];
  }
  return {
    wheel,
    previous_id: cur.id,
    id: targetId,
    model: 777,
    mode: 1,
    torque: 0,
    lock: 1,
    voltage: lastVolt,
    temperature: lastTemp,
    status: 0,
  };
}
