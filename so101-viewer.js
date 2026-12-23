"use strict";

const JOINTS = {
  shoulder_pan: "Shoulder pan",
  shoulder_lift: "Shoulder lift",
  elbow_flex: "Elbow flex",
  wrist_flex: "Wrist flex",
  wrist_roll: "Wrist roll",
  gripper: "Gripper",
};
const DEGREES = Math.PI / 180;
const {home: HOME, limits: LIMITS, gripperAngles: [GRIP_MIN, GRIP_MAX]} = SO101_ROUTE_SETTINGS;
const GRIP_HOME = (HOME.gripper - GRIP_MIN) / (GRIP_MAX - GRIP_MIN) * 100;
const V1 = "so101-tabletop-route-v1", V2 = "so101-tabletop-route-v2";
const DRAFT = "so101-tabletop-move-set-v1";
const get = id => document.getElementById(id);
const field = joint => joint === "gripper" ? "position_pct" : "offset_deg";
const routeActions = step => step.actions ?? [step];

function validateRoute(route, {grouped = false} = {}) {
  if (![V1, V2, DRAFT].includes(route?.schema) || !Array.isArray(route.steps)
      || route.steps.length < 1 || route.steps.length > 32) {
    throw new Error("Choose an SO-101 route file with 1 to 32 steps.");
  }
  route.steps.forEach((group, i) => {
    const actions = grouped ? routeActions(group) : [group];
    if (!Array.isArray(actions) || !actions.length || actions.length > 6 ||
        new Set(actions.map(action => action?.joint)).size !== actions.length) {
      throw new Error(`Step ${i + 1}: choose up to six different joints.`);
    }
    for (const step of actions) {
      const joint = step?.joint, key = field(joint);
      if (typeof joint !== "string" || !Object.hasOwn(JOINTS, joint)
          || Object.keys(step).length !== 2 || (route.schema === V1 && joint === "gripper")) {
        throw new Error(`Step ${i + 1}: choose a listed joint and its matching unit.`);
      }
      const value = step[key], [low, high] = route.schema === V1 ? [-15, 15] : LIMITS[joint];
      if (!Number.isFinite(value) || value < low || value > high) {
        throw new Error(`Step ${i + 1}: ${JOINTS[joint]} must be between ${low} and ${high}.`);
      }
    }
  });
  return route.steps;
}

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const subtract = (a, b) => a.map((value, i) => value - b[i]);
const dot = (a, b) => a.reduce((sum, value, i) => sum + value * b[i], 0);
const normalize = v => v.map(value => value / Math.hypot(...v));
function multiply(a, b) {
  return Array.from({length: 16}, (_, i) => {
    const row = i % 4, col = i - row;
    return a[row] * b[col] + a[4 + row] * b[col + 1] + a[8 + row] * b[col + 2] + a[12 + row] * b[col + 3];
  });
}
function rotate(axis, angle) {
  const [x, y, z] = axis;
  const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
  return [c+x*x*t, y*x*t+z*s, z*x*t-y*s, 0, x*y*t-z*s, c+y*y*t, z*y*t+x*s, 0,
          x*z*t+y*s, y*z*t-x*s, c+z*z*t, 0, 0, 0, 0, 1];
}
function transform(xyz, [r, p, y]) {
  const matrix = multiply(multiply(rotate([0, 0, 1], y), rotate([0, 1, 0], p)), rotate([1, 0, 0], r));
  matrix.splice(12, 3, ...xyz);
  return matrix;
}
function cameraMatrix(yaw, pitch, aspect, {target, distance}) {
  const back = [Math.cos(yaw) * Math.cos(pitch), Math.sin(yaw) * Math.cos(pitch), Math.sin(pitch)];
  const eye = target.map((value, i) => value + distance * back[i]);
  const right = normalize(cross([0, 0, 1], back)), up = cross(back, right);
  const view = [
    right[0], up[0], back[0], 0, right[1], up[1], back[1], 0, right[2], up[2], back[2], 0,
    -dot(right, eye), -dot(up, eye), -dot(back, eye), 1,
  ];
  const f = 1 / Math.tan(21 * DEGREES), near = 0.02, far = 6;
  return multiply([f/aspect,0,0,0, 0,f,0,0, 0,0,(near+far)/(near-far),-1,
    0,0,2*near*far/(near-far),0], view);
}

const singleView = {yaw: -1.05, target: [0.13, 0, 0.10], distance: 0.64};
const dualView = {yaw: 0.6, target: [0, 0, 0.12], distance: 0.78};
const lekiwiView = {yaw: -0.95, target: [0, 0, 0.14], distance: 1.08};
const lekiwiWheelAngles = [240, 0, 120].map(deg => (deg - 90) * DEGREES);
// XLeRobot de51ed34cfe29ba1ca6d910a8e656fff6fd949ae
// simulation/Maniskill/assets/xlerobot/xlerobot.urdf, arm_base_joint[_2].
// Bring the common 0.760 m mounting plane to tabletop height. The reference
// arm's pan offset points along -Y, while our SO-101's points along +X.
// Its +90-degree mounting yaw therefore corresponds to zero yaw here.
// A uses the robot's right mount (-Y), and B uses its left mount (+Y).
const xleRobotMounts = {
  A: {position: [-0.135, -0.133, 0], yaw: 0, tint: [0.48, 0.91, 0.77]},
  B: {position: [-0.135, 0.133, 0], yaw: 0, tint: [0.56, 0.71, 0.99]},
};

function createViewer(canvas, model, resetButton = get("camera")) {
  const gl = canvas.getContext("webgl", {antialias: true});
  if (!gl) throw new Error("3D is unavailable. Try Chrome, Edge, or Safari with graphics acceleration.");
  function shader(kind, source) {
    const result = gl.createShader(kind);
    gl.shaderSource(result, source);
    gl.compileShader(result);
    if (!gl.getShaderParameter(result, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(result));
    return result;
  }
  const program = gl.createProgram();
  gl.attachShader(program, shader(gl.VERTEX_SHADER, `
    attribute vec3 position, normal;
    uniform mat4 world, camera;
    varying vec3 surfaceNormal;
    void main() {
      gl_Position = camera * world * vec4(position, 1.0);
      surfaceNormal = mat3(world) * normal;
    }`));
  gl.attachShader(program, shader(gl.FRAGMENT_SHADER, `
    precision mediump float;
    uniform vec3 color;
    varying vec3 surfaceNormal;
    void main() {
      vec3 n = normalize(surfaceNormal);
      float light = 0.46 + 0.54 * max(dot(n, normalize(vec3(0.2, -0.5, 1.0))), 0.0);
      gl_FragColor = vec4(color * light, 1.0);
    }`));
  gl.linkProgram(program);
  if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);
  gl.enable(gl.DEPTH_TEST);
  const positions = gl.getAttribLocation(program, "position"), normals = gl.getAttribLocation(program, "normal");
  const world = gl.getUniformLocation(program, "world"), camera = gl.getUniformLocation(program, "camera");
  const color = gl.getUniformLocation(program, "color");
  gl.enableVertexAttribArray(positions);
  gl.enableVertexAttribArray(normals);

  function upload(triangles) {
    const data = new Float32Array(triangles.length * 2);
    for (let i = 0; i < triangles.length; i += 9) {
      const a = triangles.slice(i, i+3), b = triangles.slice(i+3, i+6), c = triangles.slice(i+6, i+9);
      const face = cross(subtract(b, a), subtract(c, a));
      const normal = Math.hypot(...face) ? normalize(face) : [0, 0, 1];
      for (let j = 0; j < 3; j++) {
        data.set(triangles.slice(i+j*3, i+j*3+3), i*2+j*6);
        data.set(normal, i*2+j*6+3);
      }
    }
    const buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    return [buffer, triangles.length / 3];
  }
  const meshes = Object.fromEntries(Object.entries(model.meshes).map(([key, packed]) => {
    const bytes = Uint8Array.from(atob(packed), letter => letter.charCodeAt(0));
    const raw = new DataView(bytes.buffer);
    const points = Array.from({length: bytes.length / 2}, (_, i) => raw.getInt16(i * 2, true) * model.meshUnit);
    return [key, upload(points)];
  }));
  const bench = upload([-.19,-.23,0, .47,-.23,0, .47,.23,0, -.19,-.23,0, .47,.23,0, -.19,.23,0]);
  const wideBench = upload([-.30,-.34,0, .42,-.34,0, .42,.34,0, -.30,-.34,0, .42,.34,0, -.30,.34,0]);
  const tabletop = transform([0, 0, getStudioBenchGeometry().bench_z_m], [0, 0, 0]);
  const root = transform([0,0,0], [0,0,0]);
  const mounts = Object.fromEntries(Object.entries(xleRobotMounts).map(([key, {position, yaw}]) =>
    [key, transform(position, [0, 0, yaw])]));
  // Each SO-101 servo is mounted on the parent link of the joint it drives.
  const motorLinks = Object.fromEntries(model.joints.map(([joint, parent]) => [joint, parent]));
  let view = singleView, yaw = view.yaw, pitch = 0.47, pointer, instances = [{}];
  let estimate, patch, patchKey = null;
  const dotMesh = upload([0,0,.006, -.006,0,0, 0,-.006,0, 0,0,.006, 0,-.006,0, .006,0,0,
    0,0,.006, .006,0,0, 0,.006,0, 0,0,.006, 0,.006,0, -.006,0,0,
    0,0,-.006, 0,-.006,0, -.006,0,0, 0,0,-.006, .006,0,0, 0,-.006,0,
    0,0,-.006, 0,.006,0, .006,0,0, 0,0,-.006, -.006,0,0, 0,.006,0]);
  function boxTris(sx, sy, sz) {
    const x = sx / 2, y = sy / 2, z = sz / 2;
    const p = [[-x,-y,-z],[x,-y,-z],[x,y,-z],[-x,y,-z],[-x,-y,z],[x,-y,z],[x,y,z],[-x,y,z]];
    const faces = [[4,5,6,7],[0,3,2,1],[1,2,6,5],[3,0,4,7],[2,3,7,6],[0,1,5,4]];
    return faces.flatMap(([a,b,c,d]) => [...p[a],...p[b],...p[c], ...p[a],...p[c],...p[d]]);
  }
  function diskTris(radius, height, segs = 18) {
    const h = height / 2, out = [];
    for (let i = 0; i < segs; i++) {
      const a0 = i / segs * Math.PI * 2, a1 = (i + 1) / segs * Math.PI * 2;
      const x0 = Math.cos(a0) * radius, y0 = Math.sin(a0) * radius;
      const x1 = Math.cos(a1) * radius, y1 = Math.sin(a1) * radius;
      out.push(0,0,h, x0,y0,h, x1,y1,h);
      out.push(0,0,-h, x1,y1,-h, x0,y0,-h);
      out.push(x0,y0,-h, x1,y1,-h, x1,y1,h, x0,y0,-h, x1,y1,h, x0,y0,h);
    }
    return out;
  }
  function floorGridTris(half = 1.2, step = 0.2, width = 0.004) {
    const out = [];
    const strip = (x0, y0, x1, y1) => {
      out.push(x0,y0,0.0005, x1,y0,0.0005, x1,y1,0.0005, x0,y0,0.0005, x1,y1,0.0005, x0,y1,0.0005);
    };
    for (let v = -half; v <= half + 1e-6; v += step) {
      strip(v - width, -half, v + width, half);
      strip(-half, v - width, half, v + width);
    }
    return out;
  }
  const floorPlane = upload([-1.2,-1.2,0, 1.2,-1.2,0, 1.2,1.2,0, -1.2,-1.2,0, 1.2,1.2,0, -1.2,1.2,0]);
  const floorGrid = upload(floorGridTris(1.2, 0.2, 0.003));
  const unitDeck = upload(diskTris(1, 0.018, 6));
  const unitWheel = upload(diskTris(1, 0.032, 16));
  const unitHubBar = upload(boxTris(1.55, 0.22, 0.042));
  const deckBay = upload(boxTris(0.11, 0.085, 0.028));
  const headingArrow = upload([0.08,0,0.012, -0.02,-0.045,0.012, -0.02,0.045,0.012]);
  let baseState = null;
  function part([buffer, length], matrix, tint) {
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.vertexAttribPointer(positions, 3, gl.FLOAT, false, 24, 0);
    gl.vertexAttribPointer(normals, 3, gl.FLOAT, false, 24, 12);
    gl.uniformMatrix4fv(world, false, matrix);
    gl.uniform3fv(color, tint);
    gl.drawArrays(gl.TRIANGLES, 0, length);
  }
  function drawArm(label, pose, activeMotor, root, bodyTint) {
    const frames = {base_link: root};
    for (const [name, parent, child, xyz, rpy, axis] of model.joints) {
      const angle = name === "gripper"
        ? GRIP_MIN + (pose[name] ?? GRIP_HOME) / 100 * (GRIP_MAX - GRIP_MIN)
        : (HOME[name] ?? 0) + (pose[name] ?? 0) * DEGREES;
      frames[child] = multiply(multiply(frames[parent], transform(xyz, rpy)), rotate(axis, angle));
    }
    if (estimate?.marker && (estimate.label ? estimate.label === label : view !== dualView) && frames[estimate.marker.link]) {
      part(dotMesh, multiply(frames[estimate.marker.link], transform(estimate.marker.local_xyz_m, [0,0,0])), [.25,1,.45]);
    }
    for (const [link, visuals] of Object.entries(model.links)) {
      for (const [mesh, xyz, rpy, material] of visuals) {
        const isServo = material === "sts3215";
        const highlighted = isServo && (activeMotor?.joints ?? [activeMotor?.joint])
          .some(joint => link === motorLinks[joint]);
        const highlight = activeMotor?.mode === "physical" ? [0.25,0.80,1] : [1,0.74,0.20];
        const tint = highlighted ? highlight : isServo ? [0.39,0.45,0.48] : link === activeMotor?.closestLink ? [0.93,0.56,0.45] : bodyTint;
        part(meshes[mesh], multiply(frames[link], transform(xyz, rpy)), tint);
      }
    }
  }
  function scaleMatrix(m, sx, sy, sz) {
    return [
      m[0]*sx, m[1]*sx, m[2]*sx, m[3]*sx,
      m[4]*sy, m[5]*sy, m[6]*sy, m[7]*sy,
      m[8]*sz, m[9]*sz, m[10]*sz, m[11]*sz,
      m[12], m[13], m[14], m[15],
    ];
  }
  function drawFrame() {
    gl.viewport(0, 0, canvas.width, canvas.height);
    gl.clearColor(0.062, 0.11, 0.115, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const activeCam = baseState?.visible
      ? {...view, target: [baseState.x ?? 0, baseState.y ?? 0, view.target[2]]}
      : view;
    const matrix = cameraMatrix(yaw, pitch, canvas.width / canvas.height, activeCam);
    gl.uniformMatrix4fv(camera, false, matrix);
    if (baseState?.visible) {
      part(floorPlane, root, [0.10, 0.16, 0.17]);
      part(floorGrid, root, [0.18, 0.28, 0.30]);
      const wr = Math.max(0.015, baseState.wheelRadiusM ?? 0.05);
      const br = Math.max(0.06, baseState.baseRadiusM ?? 0.125);
      const deckZ = wr + 0.022;
      const baseRoot = transform([baseState.x ?? 0, baseState.y ?? 0, 0], [0, 0, baseState.yaw ?? 0]);
      part(unitDeck, scaleMatrix(multiply(baseRoot, transform([0, 0, deckZ], [0, 0, Math.PI / 6])), br * 0.94, br * 0.94, 1), [0.22, 0.29, 0.34]);
      part(deckBay, multiply(baseRoot, transform([-br * 0.36, 0, deckZ + 0.022], [0, 0, 0])), [0.14, 0.19, 0.23]);
      part(headingArrow, multiply(baseRoot, transform([br * 0.72, 0, deckZ], [0, 0, 0])), [1, 0.74, 0.20]);
      const wheelAngles = baseState.wheelAngles ?? [0, 0, 0];
      lekiwiWheelAngles.forEach((angle, i) => {
        const radial = [Math.sin(angle), -Math.cos(angle), 0];
        const wx = radial[0] * br, wy = radial[1] * br;
        const wFrame = multiply(
          multiply(baseRoot, transform([wx, wy, wr], [0, 0, angle])),
          rotate([1, 0, 0], Math.PI / 2),
        );
        const spun = multiply(wFrame, rotate([0, 0, 1], -(wheelAngles[i] ?? 0)));
        part(unitWheel, scaleMatrix(spun, wr, wr, 1), [0.17, 0.19, 0.22]);
        part(unitHubBar, scaleMatrix(spun, wr, wr, 1), baseState.highlightWheel === i ? [1, 0.74, 0.20] : [0.48, 0.91, 0.77]);
      });
      if (baseState.showArm !== false) {
        const armRoot = multiply(baseRoot, transform([br * 0.18, 0, deckZ + 0.012], [0, 0, 0]));
        const inst = instances[0] ?? {};
        drawArm(inst.label ?? "A", inst.pose ?? {}, inst.motor, armRoot, xleRobotMounts.A.tint);
      }
      return;
    }
    part(view === dualView ? wideBench : bench, tabletop, [0.13,0.21,0.22]);
    if (estimate) {
      gl.disable(gl.DEPTH_TEST);
      const mount = view === dualView && estimate.label ? mounts[estimate.label] : root;
      if (patch) part(patch, mount, [.65,.30,.90]);
      const colors = [[1,.35,.25], [.25,.8,1], [1,.8,.2], [.9,.45,.9]];
      for (const [i, point] of [...(estimate.points || []), ...(estimate.check ? [estimate.check] : [])].entries())
        if (point) part(dotMesh, multiply(mount, transform(point, [0,0,0])), colors[i]);
      gl.enable(gl.DEPTH_TEST);
    }
    for (const {label, pose = {}, motor, badge} of instances) {
      const mount = view === dualView ? xleRobotMounts[label] : undefined;
      drawArm(label, pose, motor, mount ? mounts[label] : root, mount?.tint ?? xleRobotMounts.A.tint);
      if (badge) {
        const point = mount?.position ?? [0, 0, 0];
        const [x, y, , w] = [0, 1, 2, 3].map(row =>
          matrix[row] * point[0] + matrix[row + 4] * point[1] + matrix[row + 12]);
        badge.hidden = false;
        badge.style.left = (50 + 50 * x / w) + "%";
        badge.style.top = (50 - 50 * y / w) + "%";
      }
    }
  }
  function render(offsets, motor) {
    render.scene([{pose: offsets, motor}]);
  }
  function resetView() {
    yaw = view.yaw;
    pitch = .47;
    drawFrame();
  }
  render.scene = next => {
    const nextView = baseState?.visible ? lekiwiView : next.length === 2 ? dualView : singleView;
    instances = next;
    if (nextView === view) drawFrame();
    else {
      view = nextView;
      resetView();
    }
  };
  render.base = next => {
    baseState = next?.visible ? next : null;
    const nextView = baseState ? lekiwiView : instances.length === 2 ? dualView : singleView;
    if (nextView === view) drawFrame();
    else {
      view = nextView;
      resetView();
    }
  };
  render.benchEstimate = next => {
    const nextKey = next?.plane && next.points?.length === 3 ? JSON.stringify(next.points) : null;
    if (nextKey !== patchKey) {
      if (patch) { gl.deleteBuffer(patch[0]); patch = undefined; }
      patchKey = nextKey;
      if (nextKey) patch = upload(next.points.flat());
    }
    estimate = next;
    drawFrame();
  };
  function orbit(dx, dy) {
    yaw -= dx;
    pitch = Math.max(-0.25, Math.min(1.35, pitch + dy));
    drawFrame();
  }
  canvas.addEventListener("pointerdown", event => {
    canvas.setPointerCapture(event.pointerId);
    pointer = [event.clientX, event.clientY];
  });
  canvas.addEventListener("pointermove", event => {
    if (!pointer) return;
    orbit((event.clientX - pointer[0]) * 0.009, (event.clientY - pointer[1]) * 0.009);
    pointer = [event.clientX, event.clientY];
  });
  canvas.addEventListener("lostpointercapture", () => { pointer = undefined; });
  canvas.addEventListener("keydown", event => {
    const moves = {ArrowLeft: [-.12,0], ArrowRight: [.12,0], ArrowUp: [0,.12], ArrowDown: [0,-.12]};
    if (!moves[event.key]) return;
    event.preventDefault();
    orbit(...moves[event.key]);
  });
  if (resetButton) resetButton.onclick = resetView;
  drawFrame();
  return render;
}
