const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

const joints = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'];
const source = fs.readFileSync(path.join(__dirname, '../pages-serial.js'), 'utf8');

function controller(options = {}) {
  let now = 0;
  let arm;
  const commands = [];
  const torqueReads = [];
  const samples = [];
  const pose = Object.fromEntries(joints.map(joint => [joint, 2000]));
  const goals = {...pose};
  let exactAt;
  let torque = (options.holding ?? true) ? 1 : 0;
  const targets = options.targets ?? {elbow_flex: 2040};
  const context = vm.createContext({
    JOINTS: Object.fromEntries(joints.map(joint => [joint, joint])),
    LIMITS: Object.fromEntries(joints.map(joint => [joint, joint === 'gripper' ? [0, 100] : [-180, 180]])),
    performance: {now: () => now},
    setTimeout: (callback, delay) => {
      now += delay;
      options.onTick?.({now, arm, exactAt});
      callback();
    },
  });
  require("./bench-usb-harness.cjs").loadBench(context,{matched:true,packetFeedback:true});
  if (options.motorHealth) vm.runInContext(fs.readFileSync(path.join(__dirname, '../motor-health.js'), 'utf8'), context);
  vm.runInContext(source + '\nthis.Controller = BrowserFollower;', context);
  const bus = {
    async positions() {
      for (const joint of joints) {
        pose[joint] += Math.sign(goals[joint] - pose[joint]) * Math.min(options.stepTicks?.[joint] ?? 3, Math.abs(goals[joint] - pose[joint]));
      }
      options.onSample?.({now, pose, goals, exactAt, targets, arm, advance: ms => { now += ms; }});
      samples.push({now, pose: {...pose}});
      return {...pose};
    },
    async write(register, values) {
      assert.ok(register === 42 || register === 40);
      commands.push({now, register, values: {...values}});
      if (register === 42) {
        Object.assign(goals, values);
        if (Object.keys(targets).every(joint => values[joint] === targets[joint])) exactAt ??= now;
      }
      if (register === 40) torque = Object.values(values)[0];
      options.onWrite?.({register, arm});
    },
    async read(id, register) {
      if (register === 40) { torqueReads.push({id, value:torque, writes:commands.length}); return Uint8Array.of(torque); }
      assert.equal(register, 42);
      const goal = options.onRead?.({id, exactAt, goals}) ?? goals[joints[id - 1]];
      return Uint8Array.of(goal & 255, goal >> 8);
    },
  };
  const calibration = Object.fromEntries(joints.map(joint => [joint, {range_min: 1000, range_max: 3000}]));
  arm = new context.Controller(bus, 'A', calibration, Object.fromEntries(joints.map(joint => [joint, 1])), {...pose});
  const config = {calibration,motors:Object.fromEntries(joints.map(j=>[j,{active_cap:1000,power_on_cap:1000}]))};
  arm.benchConfig = arm.bench.configIdentity(config);
  context.readArmConfig = async()=>config;
  arm.holding = options.holding ?? true;
  return {arm, commands, torqueReads, samples, targets, expected: {...pose}, clock: () => now, exactAt: () => exactAt};
}

test('commands the exact final goal and verifies it for at least 500 ms', async () => {
  const run = controller();
  await run.arm.moveTogether(run.targets, run.expected);
  assert.equal(run.commands.at(-1).values.elbow_flex, 2040);
  assert.ok(run.clock() - run.exactAt() >= 500);
  assert.ok(run.samples.at(-1).pose.elbow_flex >= 2035);
});

test('an ordinary move rejects a first encoder receipt more than 500 ms after prewrite', async () => {
  let scans = 0;
  const run = controller({onSample({now, arm, advance}) {
    scans++;
    if (scans === 2) {
      advance(300);
      arm.bus.feedback.shoulder_pan = {sampled_at:now};
    }
    if (scans === 3) advance(310);
  }});
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /shoulder_pan.*feedback gap/i);
  assert.equal(run.arm.motionTrace[0].elapsed_ms, 310);
  assert.equal(run.arm.motionFailure.feedback.shoulder_pan.sampled_at, 610);
  assert.equal(run.commands.length, 2);
});

test('an ordinary move still requires a completed scan within 500 ms of issue', async () => {
  let delayed = false;
  const run = controller({onSample({now, arm, exactAt, advance}) {
    if (exactAt === undefined || delayed) return;
    delayed = true;
    advance(510);
    for (const joint of joints) arm.bus.feedback[joint] = {sampled_at:now + 490};
  }});
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /continuous observation window/i);
  assert.equal(run.arm.motionTrace[0].elapsed_ms, 510);
  assert.ok(joints.every(j => run.arm.motionFailure.feedback[j].sampled_at === 490));
  assert.equal(run.commands.length, 2);
});

test('an ordinary move measures the complete scan gap across work before issue', async () => {
  let advanceClock, delayed = false;
  const run = controller({onSample({now, arm, exactAt, advance}) {
    advanceClock = advance;
    if (exactAt === undefined || delayed) return;
    delayed = true;
    advance(210);
    for (const joint of joints) arm.bus.feedback[joint] = {sampled_at:now + 190};
  }});
  const prewrite = run.arm.benchPrewrite;
  run.arm.benchPrewrite = async function(...args) {
    const checked = await prewrite.apply(this, args);
    advanceClock(300);
    return checked;
  };
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /continuous observation window/i);
  assert.equal(run.arm.motionTrace[0].elapsed_ms, 210);
  assert.ok(joints.every(j => run.arm.motionFailure.feedback[j].sampled_at === 490));
  assert.equal(run.commands.length, 2);
});

test('the observation window owns its seed packet times', async () => {
  let scans = 0;
  const {arm, clock} = controller({onSample({advance}) { advance(++scans === 1 ? 300 : 310); }});
  const before = await arm.bus.positions();
  arm.bus.feedback.shoulder_pan.sampled_at = 0;
  const checked = arm.bench.readSample(before);
  const window = arm.bench.startFeedbackWindow(clock(), checked);
  checked.sampled_at.shoulder_pan = 300;
  arm.bus.feedback.shoulder_pan.sampled_at = 300;
  const next = await arm.bus.positions();
  assert.throws(() => arm.bench.readSample(next, window), /shoulder_pan.*feedback gap/i);
});

test('sends exact goals even when all axes start within tolerance', async () => {
  const run = controller({targets: {elbow_flex: 2003, shoulder_lift: 1997}});
  await run.arm.moveTogether(run.targets, run.expected);
  assert.deepEqual(run.commands.at(-1).values, run.targets);
  assert.ok(run.clock() >= 500);
});

test('delivers exact final goals for simultaneous axes', async () => {
  const run = controller({targets: {elbow_flex: 2040, shoulder_lift: 1960}});
  await run.arm.moveTogether(run.targets, run.expected);
  assert.deepEqual(run.commands.at(-1).values, run.targets);
  assert.ok(run.clock() - run.exactAt() >= 500);
});

test('restarts continuous hold verification after transient drift', async () => {
  const run = controller({
    targets: {elbow_flex: 2003},
    onSample({now, pose, exactAt}) {
      if (exactAt !== undefined && now - exactAt >= 150 && now - exactAt <= 250) pose.elbow_flex = 2010;
    },
  });
  await run.arm.moveTogether(run.targets, run.expected);
  assert.ok(run.clock() - run.exactAt() >= 800);
  assert.ok(run.commands.every(command => command.values.elbow_flex === 2003));
});

test('does not report success if the final goal cannot be held', async () => {
  const run = controller({
    targets: {elbow_flex: 2003},
    onSample({pose, exactAt}) {
      if (exactAt !== undefined) pose.elbow_flex = 2010;
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not reach the target/);
  assert.equal(run.arm.moving, false);
});

test('Stop interrupts settling and replaces the outstanding goal with measured position', async () => {
  const run = controller({
    targets: {elbow_flex: 2003},
    onTick({now, arm, exactAt}) {
      if (exactAt !== undefined && now - exactAt >= 200) arm.stopped = true;
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /Movement stopped/);
  assert.ok(run.commands.slice(0, -1).every(command => command.now < run.clock()));
  assert.equal(run.commands.at(-1).values.elbow_flex, run.samples.at(-1).pose.elbow_flex);
  assert.equal(run.arm.moving, false);
});

test('establishes holding before a near-target final command', async () => {
  const run = controller({targets: {elbow_flex: 2003}, holding: false});
  await run.arm.moveTogether(run.targets, run.expected);
  assert.equal(run.commands[0].register, 42);
  assert.equal(run.commands[1].register, 40);
  assert.equal(run.commands[2].values.elbow_flex, 2003);
  assert.ok(run.clock() - run.exactAt() >= 500);
});

test('Stop during holding setup prevents the final command', async () => {
  const run = controller({
    targets: {elbow_flex: 2003}, holding: false,
    onWrite({register, arm}) {
      if (register === 40) arm.stopped = true;
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /Movement stopped/);
  assert.equal(run.exactAt(), undefined);
});

test('rejects out-of-range targets before any servo command', async () => {
  const run = controller({targets: {elbow_flex: 3001}});
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /outside its calibrated limits/);
  assert.equal(run.commands.length, 0);
});

test('rejects an out-of-range starting encoder before sending a direct target', async () => {
  const run = controller({targets: {elbow_flex: 2900},
    onSample({pose}) { pose.elbow_flex = 3001; },
  });
  run.expected.elbow_flex = 3000;
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /outside its calibrated limits/);
  assert.equal(run.commands.length, 0);
});

test('checks stationary joints throughout settling', async () => {
  const run = controller({
    targets: {elbow_flex: 2003},
    onSample({pose, exactAt}) {
      if (exactAt !== undefined) pose.shoulder_pan = 2030;
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /left the reviewed starting pose/);
  assert.equal(run.arm.moving, false);
});

test('uses the gripper percentage tolerance while verifying its hold', async () => {
  const run = controller({targets: {gripper: 2080}});
  await run.arm.moveTogether(run.targets, run.expected);
  assert.equal(run.commands.at(-1).values.gripper, 2080);
  assert.ok(run.clock() - run.exactAt() >= 500);
});

test('rejects a final target that the servo did not accept', async () => {
  const run = controller({
    targets: {elbow_flex: 2003},
    onRead({id, exactAt}) {
      if (id === 3 && exactAt !== undefined) return 2002;
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not accept its final target/);
  assert.equal(run.arm.moving, false);
});

test('overcomes a breakaway threshold larger than the old one-degree lead cap', async () => {
  let released = false;
  const run = controller({targets: {elbow_flex: 2060},
    onSample({pose, goals}) {
      released ||= goals.elbow_flex - 2000 >= 18;
      if (!released) pose.elbow_flex = 2000;
    },
  });
  await run.arm.moveTogether(run.targets, run.expected);
  assert.ok(released);
  assert.equal(run.commands.at(-1).values.elbow_flex, 2060);
  assert.ok(run.clock() - run.exactAt() >= 500);
});

test('delivers the final target even when measured position never enters arrival tolerance', async () => {
  const run = controller({targets: {elbow_flex: 2020},
    onSample({pose}) { pose.elbow_flex = 2000; },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not reach the target/);
  assert.notEqual(run.exactAt(), undefined);
});

test('sends a reviewed large target directly, then stops if the joint stays blocked', async () => {
  const run = controller({targets: {elbow_flex: 2200},
    onSample({pose}) { pose.elbow_flex = 2000; },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not reach the target/);
  assert.equal(run.commands[0].values.elbow_flex, 2200);
  assert.equal(run.commands.at(-1).values.elbow_flex, 2000);
});

test('sends multiple joint targets together once without intermediate ramp goals', async () => {
  const run = controller({targets: {elbow_flex: 2200, shoulder_lift: 1800, gripper: 2400}, stepTicks: {gripper: 6}});
  await run.arm.moveTogether(run.targets, run.expected);
  assert.equal(run.commands.filter(c => c.register === 42).length, 1);
  assert.equal(run.exactAt(), 0);
  assert.deepEqual(run.commands.at(-1).values, run.targets);
});

test('reports when a failure cannot be replaced with a measured holding goal', async () => {
  let failedRead = false;
  const run = controller({targets: {elbow_flex: 2003},
    onRead({exactAt}) {
      if (exactAt !== undefined) { failedRead = true; throw new Error('USB disconnected'); }
    },
    onSample() { if (failedRead) throw new Error('USB disconnected'); },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /USB disconnected.*Could not hold the measured position/);
  assert.equal(run.arm.moving, false);
  assert.equal(run.arm.stopped, true);
});

test('detects an ignored abort holding command even when the USB write succeeds', async () => {
  const run = controller({targets: {elbow_flex: 2200},
    onSample({pose}) { pose.elbow_flex = 2000; },
    onRead({id, goals}) { if (id === 3 && goals.elbow_flex === 2000) return 2050; },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not reach.*Could not hold the measured position/);
  assert.equal(run.commands.at(-1).values.elbow_flex, 2000);
});

test('aborts unexpected motion beyond the reviewed start-to-target corridor', async () => {
  const run = controller({targets: {elbow_flex: 2040},
    onSample({pose, exactAt}) { if (exactAt !== undefined) pose.elbow_flex = 1900; },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /left the reviewed movement path/);
  assert.equal(run.commands.at(-1).values.elbow_flex, 1900);
});

test('reads position and drive feedback in a single read-only block per motor', async () => {
  const context = vm.createContext({JOINTS: Object.fromEntries(joints.map(j => [j, j])), performance: {now: () => 123}});
  vm.runInContext(source + '\nthis.Serial = ServoSerial;', context);
  const serial = Object.create(context.Serial.prototype);
  const reads = [];
  serial.read = async (id, address, count) => {
    reads.push([id, address, count]);
    return Uint8Array.of(208, 7, 0, 0, 188, 6, 73, 31, 0, 0, 1, 0, 0, 20, 0);
  };
  const pose = await serial.positions();
  assert.equal(pose.elbow_flex, 2000);
  assert.ok(reads.every(([, address, count]) => address === 56 && count === 15));
  assert.equal(reads.length, 6);
  assert.equal(serial.feedback.elbow_flex.drive_pct, 70);
  assert.equal(serial.feedback.elbow_flex.drive_direction, -1);
  assert.equal(serial.feedback.elbow_flex.current_mA, 130);
  assert.equal(serial.feedback.elbow_flex.voltage, 7.3);
  assert.equal(serial.feedback.elbow_flex.status, 0);
});

test('retains a nonzero servo fault and rejects it before motion', async () => {
  const context = vm.createContext({JOINTS: Object.fromEntries(joints.map(j => [j, j])), performance: {now: () => 123}});
  vm.runInContext(source + '\nthis.Serial = ServoSerial;', context);
  const serial = Object.create(context.Serial.prototype);
  serial.read = async () => Uint8Array.of(208, 7, 0, 0, 0, 0, 73, 31, 0, 32, 0, 0, 0, 0, 0);
  await assert.rejects(serial.positions(), /status 0x20/);
  assert.equal(serial.feedback.shoulder_pan.status, 32);
});

test('retains drive peaks and reports measured target error when a move fails', async () => {
  const run = controller({targets: {elbow_flex: 2020},
    onSample({now, pose}) {
      pose.elbow_flex = 2000;
      run.arm.bus.feedback = {elbow_flex: {drive_pct: now < 1000 ? 80 : 20,
        current_mA: now < 1000 ? 1000 : 200, voltage: now < 1000 ? 7.1 : 7.4, temperature: 31, status: 0}};
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not reach.*measured.*target.*peak drive 80.*min voltage 7.10/);
  const summary = run.arm.snapshot().motion_summary.elbow_flex;
  assert.equal(summary.peak_drive_pct, 80);
  assert.equal(summary.peak_current_mA, 1000);
  assert.equal(summary.min_voltage, 7.1);
});

test('a persistent feedback fault still permits measured abort holds for all active joints', async () => {
  let fault = false;
  const run = controller({targets: {elbow_flex: 2040, shoulder_lift: 1960},
    onWrite({register}) {
      if (register === 42 && run.commands.at(-1).values.elbow_flex > 2000) fault = true;
    },
  });
  const context = vm.createContext({JOINTS: Object.fromEntries(joints.map(j => [j, j])), performance: {now: run.clock}});
  vm.runInContext(source + '\nthis.Serial = ServoSerial;', context);
  const bus = run.arm.bus, readGoal = bus.read;
  bus.read = async (id, address, count) => {
    if (address === 42 || address === 40) return readGoal(id, address, count);
    assert.equal(address, 56);
    assert.equal(count, 15);
    return Uint8Array.of(208, 7, 0, 0, 0, 0, 73, 31, 0, fault && id === 3 ? 32 : 0, 0, 0, 0, 10, 0);
  };
  bus.positions = options => context.Serial.prototype.positions.call(bus, options);
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), error =>
    /status 0x20/.test(error.message) && !/Could not hold/.test(error.message));
  assert.deepEqual(run.commands.at(-1).values, {elbow_flex: 2000, shoulder_lift: 2000});
  assert.equal(bus.feedback.elbow_flex.status, 32);
});

test('allows bounded low-effort near-target settling without relaxing arrival accuracy', async () => {
  const run = controller({targets: {elbow_flex: 2040},
    onSample({now, pose, exactAt}) {
      if (exactAt !== undefined) pose.elbow_flex = now < 5500 ? 2034 : 2040;
      run.arm.bus.feedback = {elbow_flex: {sampled_at: now, drive_pct: 14, current_mA: 100,
        voltage: 7.3, temperature: 28, status: 0}};
    },
  });
  await run.arm.moveTogether(run.targets, run.expected);
  assert.ok(run.clock() >= 6000);
  assert.equal(run.commands.filter(c => c.register === 42).length, 1);
});

test('allows bounded low-effort settling up to 1.5 deg for live 12-tick elbow_flex I=1 ramp without relaxing arrival accuracy', async () => {
  const run = controller({targets: {elbow_flex: 2040},
    onSample({now, pose, exactAt}) {
      if (exactAt !== undefined) pose.elbow_flex = now < 5000 ? 2028 : 2040;
      run.arm.bus.feedback = {elbow_flex: {sampled_at: now, drive_pct: 18.5, current_mA: 130,
        voltage: 7.2, temperature: 29, status: 0}};
    },
  });
  await run.arm.moveTogether(run.targets, run.expected);
  assert.ok(run.clock() >= 5500);
  assert.equal(run.commands.filter(c => c.register === 42).length, 1);
});

test('near-target settling remains bounded and never accepts a persistent 0.53 degree error', async () => {
  const run = controller({targets: {elbow_flex: 2040},
    onSample({now, pose, exactAt}) {
      if (exactAt !== undefined) pose.elbow_flex = 2034;
      run.arm.bus.feedback = {elbow_flex: {sampled_at: now, drive_pct: 14, current_mA: 100,
        voltage: 7.3, temperature: 28, status: 0}};
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not reach/);
  assert.ok(run.clock() >= 8000 && run.clock() < 8500);
});

for (const [name, feedback] of Object.entries({
  highDrive: {drive_pct: 31}, highCurrent: {current_mA: 800}, lowVoltage: {voltage: 6.9}, highVoltage: {voltage: 8.1}, hot: {temperature: 50},
  fault: {status: 1}, stale: {sampled_at: -1000},
})) {
  test(`does not extend near-target settling with ${name} feedback`, async () => {
    const run = controller({targets: {elbow_flex: 2040},
      onSample({now, pose, exactAt}) {
        if (exactAt !== undefined) pose.elbow_flex = 2034;
        run.arm.bus.feedback = {elbow_flex: {sampled_at: now, drive_pct: 14, current_mA: 100,
          voltage: 7.3, temperature: 28, status: 0, ...feedback}};
      },
    });
    const staleOrFault = name === "fault" || name === "stale";
    await assert.rejects(run.arm.moveTogether(run.targets, run.expected), staleOrFault ? /stale|fault/ : /did not reach/);
    if (staleOrFault) assert.equal(run.clock(), 0);
    else assert.ok(run.clock() >= 3000 && run.clock() < 3500);
  });
}

test('Stop still interrupts the extended settling window', async () => {
  const run = controller({targets: {elbow_flex: 2040},
    onSample({now, pose, exactAt}) {
      if (exactAt !== undefined) pose.elbow_flex = 2034;
      run.arm.bus.feedback = {elbow_flex: {sampled_at: now, drive_pct: 14,
        current_mA: 100, voltage: 7.3, temperature: 28, status: 0}};
    },
    onTick({now, arm}) { if (now >= 4000) arm.stopped = true; },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /Movement stopped/);
  assert.equal(run.clock(), 4000);
  assert.equal(run.commands.at(-1).values.elbow_flex, 2034);
});

test('a larger tracking error retains the three-second stop despite low drive', async () => {
  const run = controller({targets: {elbow_flex: 2040},
    onSample({now, pose, exactAt}) {
      if (exactAt !== undefined) pose.elbow_flex = 2020;
      run.arm.bus.feedback = {elbow_flex: {sampled_at: now, drive_pct: 14,
        current_mA: 100, voltage: 7.3, temperature: 28, status: 0}};
    },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), /did not reach/);
  assert.ok(run.clock() >= 3000 && run.clock() < 3500);
});

test('explicit criteria enforce selected hold and capture exact bounded encoder evidence',async()=>{
 const run=controller();await run.arm.moveTogether(run.targets,run.expected,{tolerance:0.2,hold_ms:1000});
 assert.ok(run.clock()-run.exactAt()>=1000);
 const snap=run.arm.snapshot();assert.equal(snap.motion_goals.elbow_flex.commanded_raw,2040);assert.equal(snap.motion_goals.elbow_flex.readback_raw,2040);
 assert.ok(snap.motion_trace.length>0&&snap.motion_trace.length<=256);
 assert.ok(snap.motion_trace.at(-1).actual_raw.gripper!==undefined);
});
test('invalid criteria fail before any USB writes',async()=>{
 for(const criteria of [{tolerance:0},{hold_ms:499},{hold_ms:501.2},{tolerance:Infinity}]){const run=controller();await assert.rejects(run.arm.moveTogether(run.targets,run.expected,criteria));assert.equal(run.commands.length,0);}
});
test('verification stationary-rest gate catches transient drift during motion',async()=>{
 const run=controller({onSample({now,pose,exactAt}){if(exactAt!==undefined&&now>=150&&now<=200)pose.wrist_roll=2010;else pose.wrist_roll=2000;}});
 await assert.rejects(run.arm.moveTogether(run.targets,run.expected,{tolerance:.5,hold_ms:500,stationary_raw:run.expected}),/stationary|rest/i);
});

test('stationary failures name all drifting motors and retain the decisive sample before abort reads', async () => {
  let movingReads = 0;
  const run = controller({targets: {gripper: 2040}, onSample({pose, exactAt}) {
    if (exactAt !== undefined && ++movingReads === 1) {
      pose.shoulder_lift = 2007;
      pose.wrist_flex = 1993;
    } else {
      pose.shoulder_lift = 2000;
      pose.wrist_flex = 2000;
    }
  }});
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected,
    {tolerance: .5, hold_ms: 500, stationary_raw: run.expected}), error => {
      assert.match(error.message, /stationary.*saved rest.*shoulder_lift.*wrist_flex/s);
      assert.match(error.message, /measured.*expected.*error.*tolerance/s);
      return true;
    });
  const snapshot = run.arm.snapshot(), decisive = snapshot.motion_trace.at(-1);
  assert.equal(decisive.actual_raw.shoulder_lift, 2007);
  assert.equal(decisive.actual_raw.wrist_flex, 1993);
  assert.equal(decisive.stationary_raw.shoulder_lift, 2000);
  assert.ok(decisive.stationary_errors.shoulder_lift > .5);
  assert.equal(decisive.stationary_tolerance, .5);
  assert.deepEqual(Array.from(snapshot.motion_failure.joints, entry => entry.joint), ['shoulder_lift', 'wrist_flex']);
  assert.equal(snapshot.motion_failure.joints[0].reference, 'saved_rest');
  assert.equal(snapshot.motion_failure.joints[0].actual_raw, 2007);
  assert.equal(snapshot.motion_failure.joints[0].expected_raw, 2000);
  assert.equal(snapshot.motion_failure.joints[0].tolerance, .5);
  assert.equal(run.arm.current.shoulder_lift, 2000, 'later abort read cannot replace failure evidence');
  assert.equal(run.commands.length, 2, 'only original target and existing abort hold');
  assert.ok(run.commands.every(command => Object.keys(command.values).join() === 'gripper'));
});

test('stationary diagnostics retain the independent reviewed-start corridor with looser criteria', async () => {
  const run = controller({onSample({pose, exactAt}) {
    if (exactAt !== undefined) pose.wrist_flex = 2030;
  }});
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected,
    {tolerance: 5, hold_ms: 500, stationary_raw: run.expected}), /left the reviewed starting pose.*wrist_flex/);
  assert.equal(run.arm.snapshot().motion_failure.joints[0].tolerance, 2);
});

test('stationary diagnostics keep reviewed-start and saved-rest references independent', async () => {
  const run = controller({onSample({pose, exactAt}) {
    if (exactAt !== undefined) pose.wrist_flex = 2030;
  }});
  const rest = {...run.expected, wrist_flex: 2030};
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected,
    {tolerance: 5, hold_ms: 500, stationary_raw: rest}), /left the reviewed starting pose.*wrist_flex/);
  const sample = run.arm.snapshot().motion_trace.at(-1);
  assert.equal(sample.reviewed_raw.wrist_flex, 2000);
  assert.equal(sample.stationary_raw.wrist_flex, 2030);
});
test('verification rejects drift in follower first read before any goal or torque write',async()=>{
 const run=controller({holding:false,onSample({pose}){pose.wrist_roll=2010;}});
 await assert.rejects(run.arm.moveTogether(run.targets,run.expected,{tolerance:.5,hold_ms:500,stationary_raw:run.expected}),/rest|starting/i);assert.equal(run.commands.length,0);
});
test('explicit initial hold verifies exact current goals and all torque readbacks',async()=>{
 const run=controller({holding:false});await run.arm.holdCurrentPose();assert.equal(run.arm.snapshot().holding,true);
 assert.deepEqual(run.torqueReads.slice(0,6).map(read=>[read.id,read.value,read.writes]),joints.map((_,i)=>[i+1,0,0]));
 assert.deepEqual(run.torqueReads.slice(6).map(read=>read.value),joints.map(()=>1));
 assert.deepEqual(run.commands[0].values,run.expected);assert.equal(run.commands[1].register,40);
});
test('failed torque readback never claims verified hold',async()=>{
 const run=controller({holding:false});const read=run.arm.bus.read;run.arm.bus.read=async(id,reg)=>reg===40?[0]:read(id,reg);
 await assert.rejects(run.arm.holdCurrentPose(),/torque|hold/i);assert.equal(run.arm.snapshot().holding,false);
});
test('Stop while checking initial goals prevents torque enable',async()=>{
 const run=controller({holding:false,onRead({id}){if(id===6)run.arm.stopped=true;}});
 await run.arm.holdCurrentPose();assert.equal(run.commands.filter(c=>c.register===40).length,0);assert.equal(run.arm.holding,false);
});

test('range diagnostics distinguish measured encoders, saved rest and code targets without any writes',()=>{
 const run=controller();
 for(const source of ['current','saved_rest','target']){
  assert.throws(()=>run.arm.validatePositions(source==='current'?{...run.expected,elbow_flex:999}:{elbow_flex:999},source),error=>{
   assert.equal(error.code,'JOINT_OUT_OF_RANGE');assert.equal(error.range_fault.source,source);assert.equal(error.range_fault.joint,'elbow_flex');assert.equal(error.range_fault.raw,999);assert.equal(error.range_fault.minimum_raw,1000);assert.equal(error.range_fault.maximum_raw,3000);return true;
  });
 }
 assert.equal(run.commands.length,0);
 assert.throws(()=>run.arm.validatePositions({...run.expected,elbow_flex:NaN}),error=>{assert.notEqual(error.code,'JOINT_OUT_OF_RANGE');return true;});
 assert.throws(()=>run.arm.target('elbow_flex',500),error=>{assert.equal(error.range_fault.source,'target');return true;});
});
test('valid fresh measurements clear the current range fault without changing targets or settings',()=>{
 const run=controller();assert.throws(()=>run.arm.validatePositions({...run.expected,elbow_flex:999}));assert.equal(run.arm.snapshot().range_fault.source,'current');
 run.arm.validatePositions(run.expected);assert.equal(run.arm.snapshot().range_fault,null);assert.equal(run.commands.length,0);
});

test('partial or missing current measurements cannot clear an existing range diagnosis',()=>{
 const run=controller();assert.throws(()=>run.arm.validatePositions({...run.expected,elbow_flex:999}));
 for(const partial of [{},{elbow_flex:2000},{...run.expected,wrist_roll:NaN}]){
  assert.throws(()=>run.arm.validatePositions(partial),error=>{assert.notEqual(error.code,'JOINT_OUT_OF_RANGE');return true;});
  assert.equal(run.arm.snapshot().range_fault.joint,'elbow_flex');
 }
 run.arm.validatePositions(run.expected);assert.equal(run.arm.snapshot().range_fault,null);assert.equal(run.commands.length,0);
});
test('calibration checkpoint aborts after each individual register read',async()=>{
 const ctx=vm.createContext({JOINTS:Object.fromEntries(joints.map(j=>[j,j]))});vm.runInContext(source+'\nthis.Serial=ServoSerial;',ctx);
 for(let stopAt=1;stopAt<=18;stopAt++){
  const reads=[];let stopped=false;const bus=Object.create(ctx.Serial.prototype);bus.read=async(id,reg)=>{reads.push([id,reg]);if(reads.length===stopAt)stopped=true;if(reg===3)return [9,3];if(reg===9)return [100,0,160,15];return [0,0,0]};
  await assert.rejects(ctx.Serial.prototype.calibration.call(bus,()=>{if(stopped)throw Error('stopped')}),/stopped/);
  assert.equal(reads.length,stopAt);
 }
});

test('a stall at the output cap names the cap in the failure', async () => {
  const run = controller({targets: {elbow_flex: 2020}, motorHealth: true,
    onSample({pose}) {
      pose.elbow_flex = 2000;
      run.arm.bus.feedback = {elbow_flex: {drive_pct: 25, current_mA: 300, voltage: 7.2, temperature: 30, status: 0}};
    },
  });
  run.arm.motorConfig = {motors: {elbow_flex: {p: 32, i: 1, d: 32, power_on_cap: 250, active_cap: 250}}};
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected),
    /elbow_flex did not reach the target\. Likely cause: its drive is at the 25% output cap \(raise it in Motor tuning\)\. Review the live pose/);
});

test('gravity droop without cap, sag or fault is explained as droop', async () => {
  const run = controller({targets: {elbow_flex: 2020}, motorHealth: true,
    onSample({pose}) {
      pose.elbow_flex = 2000;
      run.arm.bus.feedback = {elbow_flex: {drive_pct: 35, current_mA: 450, voltage: 7.2, temperature: 30, status: 0}};
    },
  });
  run.arm.motorConfig = {motors: {elbow_flex: {p: 24, i: 1, d: 32, power_on_cap: 1000, active_cap: 1000}}};
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected),
    /Likely cause: it settled 1\.8° short, typical of holding against gravity \(P 24; 32 reduces this\)\./);
});

test('without the health module the failure message is unchanged', async () => {
  const run = controller({targets: {elbow_flex: 2020},
    onSample({pose}) { pose.elbow_flex = 2000; },
  });
  await assert.rejects(run.arm.moveTogether(run.targets, run.expected), error => {
    assert.match(error.message, /^elbow_flex did not reach the target\. Review the live pose/);
    assert.doesNotMatch(error.message, /Likely cause/);
    return true;
  });
});

test('holdAfterFailure still writes clamped emergency hold goals when a stop-resting or active joint reads 1 tick below range_min', async () => {
  let issued = false;
  const run = controller({
    targets: {elbow_flex: 2040},
    onWrite({register}) { if (register === 42) issued = true; },
    onSample({pose}) {
      if (!issued) return;
      pose.shoulder_pan = 999;
      pose.elbow_flex = 999;
    },
  });
  await assert.rejects(
    run.arm.moveTogether(run.targets, run.expected),
    error => /shoulder_pan|range/i.test(error.message) && !/Could not hold/.test(error.message)
  );
  assert.deepEqual(run.commands.at(-1).values, {elbow_flex: 1000});
  assert.equal(run.arm.snapshot().motion_failure.abort_hold_raw.elbow_flex, 999);
});
