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
    deep:{...contact, elbow_flex:2600}, stalled:contact,
  };
  if (!Object.hasOwn(starts,scenario)) throw new Error("Unknown FAKE USB case.");
  const actual = {...starts[scenario]}, goals = {...actual};
  const torque = Object.fromEntries(joints.map(j => [j,0]));
  let goalWrites = 0, torqueWrites = 0, lastGoal, rx, opened = false;
  const snapshot = () => ({actual:{...actual}, goals:{...goals}, torque:{...torque},
    goalWrites, torqueWrites, lastGoal:lastGoal && {...lastGoal}});
  function read(id, address, length) {
    const joint = joints[id - 1], calibration = fixture.calibration[joint], motor = fixture.motors[joint];
    const bytes = new Uint8Array(72);
    const word = (at,n) => { bytes[at]=n & 255; bytes[at+1]=n >> 8; };
    word(3,777); word(9,calibration.range_min); word(11,calibration.range_max);
    word(16,motor.power_on_cap); bytes.set([motor.p,motor.d,motor.i],21);
    const homing = calibration.homing_offset;
    word(31,homing < 0 ? 2048 | -homing : homing);
    bytes[40]=torque[joint]; word(42,goals[joint]); word(48,motor.active_cap); bytes[55]=1;
    word(56,actual[joint]); word(60,100); bytes[62]=74; bytes[63]=32; word(69,18);
    return Array.from(bytes.slice(address,address+length));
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
    if (id !== 254 || operation !== 131 || !((address === 40 && width === 1) || (address === 42 && width === 2))) {
      throw new Error("The FAKE USB fixture only supports motion goals and torque writes.");
    }
    const changed = {};
    for (let i=7; i<packet.length-1; i+=width+1) {
      const joint = joints[packet[i]-1], value = packet[i+1] | (width === 2 ? packet[i+2] << 8 : 0);
      changed[joint] = value;
      if (address === 42) goals[joint] = value;
      else torque[joint] = value;
      if (torque[joint] && scenario !== "stalled") actual[joint] = goals[joint];
    }
    if (address === 42) { goalWrites++; lastGoal = changed; } else torqueWrites++;
    notify(snapshot());
  }
  return {
    connected:true, getInfo:() => ({usbVendorId:0xffff}), snapshot,
    async open() {
      if (opened) throw new Error("This FAKE USB port is already open.");
      opened = true;
      this.readable = new ReadableStream({start(controller) { rx=controller; }});
      this.writable = new WritableStream({write:send});
    },
    async close() { opened = false; },
  };
}
