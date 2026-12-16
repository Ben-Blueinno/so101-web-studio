"use strict";

// Synthetic STS3215 registers behind Web Serial streams. The app still owns
// serial packet decoding, physical-model review, every check and all timing.
function createFakeBenchPort(fixture, scenario, notify = () => {}) {
  const joints = Object.keys(fixture.calibration);
  const midpoint = Object.fromEntries(joints.map(joint => [joint, 2047]));
  const contact = fixture.poses.reported_bench_contact;
  const starts = {
    ordinary:{...midpoint, elbow_flex:2075}, midpoint,
    contact, latest:fixture.poses.latest_supported_torque_off_read,
    deep:{...contact, elbow_flex:2600}, stalled:contact, missing:midpoint,
  };
  if (!Object.hasOwn(starts,scenario)) throw new Error("Unknown FAKE USB case.");
  const byJoint = read => Object.fromEntries(joints.map(joint => [joint,read(joint)]));
  const wrap = ticks => (ticks + 4096) % 4096;
  const encodeOffset = offset => offset < 0 ? 2048 | -offset : offset;
  const decodeOffset = value => value & 2048 ? -(value & 2047) : value;
  const calibration = byJoint(joint => {
    const {range_min, range_max, homing_offset, drive_mode} = fixture.calibration[joint];
    const position = scenario === "missing" ? {range_min:0, range_max:4095, homing_offset:0}
      : {range_min, range_max, homing_offset};
    return {...position, mode:drive_mode, locked:1};
  });
  // Keep shaft position in uncorrected ticks, so EEPROM changes affect readback
  // without moving the simulated joint. Manual positions use the recorded arm's
  // coordinate system even before its offsets have been restored.
  const toShaft = (joint, ticks) => wrap(ticks + fixture.calibration[joint].homing_offset);
  const shaft = byJoint(joint => toShaft(joint,starts[scenario][joint]));
  const actual = joint => wrap(shaft[joint] - calibration[joint].homing_offset);
  const goals = byJoint(actual), torque = byJoint(() => 0);
  const limits = field => byJoint(joint => joint === "wrist_roll" ? midpoint[joint] : fixture.calibration[joint][field]);
  const manual = {low:limits("range_min"), midpoint, high:limits("range_max")};
  const widths = {9:2, 11:2, 31:2, 33:1, 40:1, 42:2, 55:1};
  const calibrationFields = {9:"range_min", 11:"range_max", 31:"homing_offset", 33:"mode", 55:"locked"};
  let goalWrites = 0, torqueWrites = 0, calibrationWrites = 0, lastGoal, rx, opened = false;
  const snapshot = () => ({actual:byJoint(actual), goals:{...goals}, torque:{...torque},
    goalWrites, torqueWrites, calibrationWrites, lastGoal:lastGoal && {...lastGoal}});
  function setManualPose(position) {
    if (!Object.hasOwn(manual,position)) throw new Error("Unknown FAKE USB manual position.");
    if (Object.values(torque).some(Boolean)) throw new Error("Turn all torque off before positioning this simulated arm by hand.");
    for (const joint of joints) shaft[joint] = toShaft(joint,manual[position][joint]);
    notify(snapshot());
  }
  function read(id, address, length) {
    const joint = joints[id - 1];
    if (!joint) throw new Error("Unknown FAKE USB motor.");
    const settings = calibration[joint], motor = fixture.motors[joint];
    const bytes = new Uint8Array(72);
    const word = (at,n) => { bytes[at]=n & 255; bytes[at+1]=n >> 8; };
    word(3,777); word(9,settings.range_min); word(11,settings.range_max);
    word(16,motor.power_on_cap); bytes.set([motor.p,motor.d,motor.i],21);
    word(31,encodeOffset(settings.homing_offset)); bytes[33]=settings.mode;
    bytes[40]=torque[joint]; word(42,goals[joint]); word(48,motor.active_cap); bytes[55]=settings.locked;
    word(56,actual(joint)); word(60,100); bytes[62]=74; bytes[63]=32; word(69,18);
    return Array.from(bytes.slice(address,address+length));
  }
  function syncWrite(packet, address, width) {
    const field = calibrationFields[address], changed = {};
    for (let i=7; i<packet.length-1; i+=width+1) {
      const joint = joints[packet[i]-1], value = packet[i+1] | (width === 2 ? packet[i+2] << 8 : 0);
      if (!joint || Object.hasOwn(changed,joint)) throw new Error("Invalid FAKE USB sync-write motor.");
      if ((width === 2 && value > 4095) || ((address === 40 || address === 55) && value > 1)) {
        throw new Error("Invalid FAKE USB register value.");
      }
      if (field && torque[joint]) throw new Error("FAKE USB calibration requires torque off.");
      if (field && address !== 55 && calibration[joint].locked) throw new Error("FAKE USB EEPROM is locked.");
      changed[joint] = value;
    }
    for (const [joint,value] of Object.entries(changed)) {
      if (field) {
        calibration[joint][field] = address === 31 ? decodeOffset(value) : value;
        continue;
      }
      if (address === 42) goals[joint] = value;
      else torque[joint] = value;
      if (torque[joint] && scenario !== "stalled") shaft[joint] = wrap(goals[joint] + calibration[joint].homing_offset);
    }
    if (address === 42) { goalWrites++; lastGoal = changed; }
    else if (address === 40) torqueWrites++;
    else calibrationWrites++;
    notify(snapshot());
  }
  function send(packet) {
    if (packet[0] !== 255 || packet[1] !== 255 || packet[3]+4 !== packet.length ||
        (packet.slice(2).reduce((total, byte) => total+byte,0) & 255) !== 255) throw new Error("Malformed FAKE USB packet.");
    const [id,,operation,address,width] = packet.slice(2);
    if (operation === 2) {
      const body = [id,width+2,0,...read(id,address,width)];
      rx.enqueue(Uint8Array.of(255,255,...body,(~body.reduce((total,n) => total+n,0)) & 255));
      return;
    }
    const payloadSize = packet.length - 8;
    if (id !== 254 || operation !== 131 || !Object.hasOwn(widths,address) || widths[address] !== width ||
        payloadSize < width+1 || payloadSize % (width+1)) {
      throw new Error("Unsupported FAKE USB write.");
    }
    syncWrite(packet,address,width);
  }
  return {
    connected:true, getInfo:() => ({usbVendorId:0xffff}), snapshot, setManualPose,
    async open() {
      if (opened) throw new Error("This FAKE USB port is already open.");
      opened = true;
      this.readable = new ReadableStream({start(controller) { rx=controller; }});
      this.writable = new WritableStream({write:send});
    },
    async close() { opened = false; },
  };
}
