// URDF simulator/display defaults (limits, gripperAngles) and real-hardware bench-model envelope (benchLimits, benchJawAngles).
const SO101_ROUTE_SETTINGS = {"home":{"shoulder_lift":-0.7,"elbow_flex":0.6,"wrist_flex":1.25,"gripper":0.45},"limits":{"gripper":[0,100],"wrist_roll":[-157.21,162.78],"wrist_flex":[-166.61,23.38],"elbow_flex":[-131.2,62.45],"shoulder_lift":[-59.89,140.1],"shoulder_pan":[-109.99,109.99]},"benchLimits":{"gripper":[0,100],"wrist_roll":[-190,190],"wrist_flex":[-191.62,48.38],"elbow_flex":[-149.38,80.62],"shoulder_lift":[-79.89,160.11],"shoulder_pan":[-130,130]},"gripperAngles":[-0.174533,1.74533],"benchJawAngles":[-0.261799,2.530727]};
const DROOP_BAND_DEG = Object.freeze({
  shoulder_pan: 0, shoulder_lift: 1.0, elbow_flex: 1.0,
  wrist_flex: 1.0, wrist_roll: 0, gripper: 0,
});
// floor(1.0 / (360 / 4095)) = 11 ticks (0.967 deg <= 1.0 deg).
const DROOP_BAND_TICKS = Object.freeze({
  shoulder_pan: 0, shoulder_lift: 11, elbow_flex: 11,
  wrist_flex: 11, wrist_roll: 0, gripper: 0,
});
function droopBandDeg(joint) { return Object.hasOwn(DROOP_BAND_DEG, joint) ? DROOP_BAND_DEG[joint] : 0; }
function droopBandTicks(joint) { return Object.hasOwn(DROOP_BAND_TICKS, joint) ? DROOP_BAND_TICKS[joint] : 0; }
