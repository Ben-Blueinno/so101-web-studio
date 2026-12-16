const {test} = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const fixture = require('./fixtures/bench-contact-arm-a.json');
const root = path.resolve(__dirname, '..');
const ctx = vm.createContext({atob});
for (const file of ['so101-route-settings.js','so101-tabletop-model.js','so101-viewer.js','bench-geometry.js','bench-map.js']) {
  if (fs.existsSync(path.join(root, file))) vm.runInContext(fs.readFileSync(path.join(root, file), 'utf8'), ctx);
}
const model = vm.runInContext('SO101_MODEL', ctx);
const settings = vm.runInContext('SO101_ROUTE_SETTINGS', ctx);
const marker = () => vm.runInContext('BENCH_MAP_MARKER', ctx);
const geo = ctx.createBenchGeometry(model, settings);
const joints = model.joints.map(j => j[0]);
const pose = value => Object.fromEntries(joints.map((j, i) => [j, value * (i + 1)]));
const near = (a,b,eps=1e-9) => assert.ok(Math.abs(a-b)<eps, `${a} != ${b}`);
const vec = value => Array.from(value);
// Independently multiply row-major homogeneous matrices, including Rz Ry Rx RPY.
const mul = (a,b) => a.map((row,i) => row.map((_,j) => row.reduce((s,v,k) => s+v*b[k][j],0)));
const unit = () => [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];
function rpy([r,p,y]) {
  const [a,b,c,d,e,f] = [Math.cos(r),Math.sin(r),Math.cos(p),Math.sin(p),Math.cos(y),Math.sin(y)];
  return [[e*c,e*d*b-f*a,e*d*a+f*b,0],[f*c,f*d*b+e*a,f*d*a-e*b,0],[-d,c*b,c*a,0],[0,0,0,1]];
}
function fixed([x,y,z], angles) { const m=rpy(angles); m[0][3]=x; m[1][3]=y; m[2][3]=z; return m; }
function axisAngle([x,y,z], q) {
  const c=Math.cos(q),s=Math.sin(q),t=1-c;
  return [[t*x*x+c,t*x*y-s*z,t*x*z+s*y,0],[t*x*y+s*z,t*y*y+c,t*y*z-s*x,0],[t*x*z-s*y,t*y*z+s*x,t*z*z+c,0],[0,0,0,1]];
}
function independentlyTransform(q, link, p) {
  const frames = {base_link: unit()};
  for (const [name,parent,child,xyz,rpyValues,axis] of model.joints) frames[child] = mul(mul(frames[parent],fixed(xyz,rpyValues)),axisAngle(axis,q[name]));
  return frames[link].slice(0,3).map(row => row[0]*p[0]+row[1]*p[1]+row[2]*p[2]+row[3]);
}

test('fixed marker is a real packed gripper vertex transformed through the documented visual', () => {
  const m=marker();
  assert.equal(m.id,'gripper-fixed-v1'); assert.equal(m.link,'gripper_link');
  assert.ok(Object.isFrozen(m) && Object.isFrozen(m.local_xyz_m));
  const [name,xyz,rotation] = model.links.gripper_link.find(v => v[0] === 'wrist_roll_follower_so101_v1.stl');
  const bytes=Buffer.from(model.meshes[name], 'base64'); let found=false;
  for (let i=0;i<bytes.length;i+=6) if (bytes.readInt16LE(i)===-13 && bytes.readInt16LE(i+2)===0 && bytes.readInt16LE(i+4)===132) found=true;
  assert.ok(found);
  const matrix=fixed(xyz,rotation), p=[-13,0,132].map(v=>v*model.meshUnit);
  matrix.slice(0,3).forEach((row,i)=>near(m.local_xyz_m[i],row[0]*p[0]+row[1]*p[1]+row[2]*p[2]+row[3],1e-9));
});

test('fixed link point agrees with independently multiplied FK for multiple poses', () => {
  for (const q of [pose(0),pose(.13),pose(-.17)]) {
    const m=marker(), expected=independentlyTransform(q,m.link,m.local_xyz_m);
    const actual=geo.linkPoint(q,m.link,m.local_xyz_m);
    actual.forEach((v,i)=>near(v,expected[i]));
    assert.notEqual(actual,geo.linkPoint(q,m.link,m.local_xyz_m));
  }
  assert.throws(()=>geo.linkPoint(pose(0),'unknown',[0,0,0]));
  assert.throws(()=>geo.linkPoint({...pose(0),gripper:NaN},'gripper_link',[0,0,0]));
  assert.throws(()=>geo.linkPoint(pose(0),'gripper_link',[0,Infinity,0]));
});

test('raw mapping uses the same frozen local marker at every pose', () => {
  const raw=Object.fromEntries(joints.map(j=>[j,2047]));
  const configuration={calibration:fixture.calibration,directions:fixture.directions};
  const registration={jaw_at_2047_rad:.5,jaw_rad_per_motor_rad:1};
  for (const q of [raw,{...raw,shoulder_pan:2100}]) {
    const expected=geo.linkPoint(geo.rawPose(q,configuration.calibration,configuration.directions,registration).angles_rad,marker().link,marker().local_xyz_m);
    vec(ctx.benchMapPoint(geo,q,configuration,registration)).forEach((v,i)=>near(v,expected[i]));
  }
});

test('fit orients planes upward and handles finite tilt', () => {
  const points=[[0,0,0],[.1,0,0],[0,.1,0]];
  let plane=ctx.fitBenchMap(points);
  assert.deepEqual(vec(plane.normal),[0,0,1]); near(plane.offset_m,0);
  plane=ctx.fitBenchMap([points[0],points[2],points[1]]);
  assert.deepEqual(vec(plane.normal).map(v=>v||0),[0,0,1]);
  const tilted=[[0,0,.1],[.1,0,.11],[0,.1,.12]];
  plane=ctx.fitBenchMap(tilted);
  for (const p of tilted) near(plane.normal.reduce((a,n,i)=>a+n*p[i],0),plane.offset_m);
  near(ctx.checkBenchMapPoint({normal:[0,0,1],offset_m:0},[0,0,.004]),.004);
});

test('fit rejects bad points, insufficient separation or altitude, and excess tilt', () => {
  for (const points of [ [[0,0,0],[NaN,0,0],[0,.1,0]], [[0,0,0],[0,0,0],[0,.1,0]], [[0,0,0],[.0499,0,0],[0,.1,0]], [[0,0,0],[.1,0,0],[.05,.019,0]], [[0,0,0],[.1,0,.03],[0,.1,0]] ]) assert.throws(()=>ctx.fitBenchMap(points));
  assert.doesNotThrow(()=>ctx.fitBenchMap([[0,0,0],[.05,0,0],[.025,.05,0]]));
  assert.doesNotThrow(()=>ctx.fitBenchMap([[0,0,0],[.1,0,0],[.05,.02,0]]));
  const a=15*Math.PI/180;
  assert.doesNotThrow(()=>ctx.fitBenchMap([[0,0,0],[.1*Math.cos(a),0,.1*Math.sin(a)],[0,.1,0]]));
  assert.throws(()=>ctx.checkBenchMapPoint({normal:[0,0,1],offset_m:0},[0,Infinity,0]));
});

function record() {
  const raw=Object.fromEntries(joints.map(j=>[j,2047]));
  const sample = point_m => ({raw_median:{...raw},scans:[0,500,1000].map(at_ms=>({at_ms,raw:{...raw}})),point_m});
  return {schema_version:1,status:'estimate_unverified',arm:'A',profile_id:'arm-a',captured_at:'2026-12-04T00:00:00.000Z',
    identity:{calibration:structuredClone(fixture.calibration),directions:structuredClone(fixture.directions),direction_verified:Object.fromEntries(joints.map(j=>[j,true])),
      model_fingerprint:'a'.repeat(64),marker:JSON.parse(JSON.stringify(marker())),registration:{jaw_at_2047_rad:.5,jaw_rad_per_motor_rad:1},mount_label:'desk'},
    contacts:[sample([0,0,0]),sample([.1,0,0]),sample([0,.1,0])],plane:{normal:[0,0,1],offset_m:123},
    check:{...sample([0,0,.004]),distance_m:123}};
}
test('validated records detach and recompute derived plane and optional distance', () => {
  const original=record(), checked=ctx.validateBenchMap(original);
  near(checked.plane.offset_m,0); near(checked.check.distance_m,.004);
  checked.contacts[0].point_m[0]=99;
  assert.equal(original.contacts[0].point_m[0],0);
});
test('record validation rejects invalid identities and evidence', () => {
  const changes=[
    r=>r.status='verified', r=>r.arm='C', r=>r.profile_id='', r=>r.captured_at='invalid',
    r=>r.identity.marker.local_xyz_m[0]+=1, r=>r.identity.directions.gripper=0,
    r=>r.identity.direction_verified.gripper='yes', r=>r.identity.model_fingerprint='',
    r=>r.identity.registration.jaw_rad_per_motor_rad=0, r=>r.identity.mount_label='',
    r=>r.contacts.pop(), r=>r.contacts[0].point_m[0]=Infinity,
    r=>r.contacts[0].scans.pop(), r=>r.contacts[0].scans[2].at_ms=999,
    r=>r.contacts[0].scans[0].raw.gripper=NaN, r=>r.contacts[0].raw_median.gripper=2048,
    r=>r.plane.normal=[0,0,-1], r=>r.plane.normal=[0,0,2], r=>r.check.distance_m=Infinity
  ];
  for (const change of changes) { const r=record(); change(r); assert.throws(()=>ctx.validateBenchMap(r), String(change)); }
});

test('link transform rejects known model links without a kinematic frame', () => {
  assert.throws(()=>geo.linkPoint(pose(0),'world',[0,0,0]), /unknown link frame/i);
});
test('fixed marker capture fails if the packed model feature disappears', () => {
  const changed=JSON.parse(JSON.stringify(model));
  const name='wrist_roll_follower_so101_v1.stl', bytes=Buffer.from(changed.meshes[name],'base64');
  for (let i=0;i<bytes.length;i+=6) if (bytes.readInt16LE(i)===-13 && bytes.readInt16LE(i+2)===0 && bytes.readInt16LE(i+4)===132) bytes.writeInt16LE(-12,i);
  changed.meshes[name]=bytes.toString('base64');
  assert.throws(()=>ctx.benchMapPoint(ctx.createBenchGeometry(changed,settings),Object.fromEntries(joints.map(j=>[j,2047])),
    {calibration:fixture.calibration,directions:fixture.directions},{jaw_at_2047_rad:.5,jaw_rad_per_motor_rad:1}), /marker/i);
});

test('fixed feature must exist in the named gripper body mesh', () => {
  const changed=JSON.parse(JSON.stringify(model));
  const body=changed.links.gripper_link.find(v=>v[0]==='wrist_roll_follower_so101_v1.stl');
  changed.meshes.impostor=changed.meshes[body[0]];
  changed.links.gripper_link.push(['impostor',body[1],body[2]]);
  const bytes=Buffer.from(changed.meshes[body[0]],'base64');
  for (let i=0;i<bytes.length;i+=6) if (bytes.readInt16LE(i)===-13 && bytes.readInt16LE(i+2)===0 && bytes.readInt16LE(i+4)===132) bytes.writeInt16LE(-12,i);
  changed.meshes[body[0]]=bytes.toString('base64');
  assert.throws(()=>ctx.createBenchGeometry(changed,settings).linkPoint(pose(0),marker().link,marker().local_xyz_m), /marker/i);
});
