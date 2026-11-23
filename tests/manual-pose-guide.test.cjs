const test=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),vm=require('node:vm');
function fixture(){
 const nodes=new Map(),frames=[];const get=id=>{if(!nodes.has(id))nodes.set(id,{hidden:true,textContent:''});return nodes.get(id);};
 const ctx=vm.createContext({SO101_ROUTE_SETTINGS:{home:{shoulder_lift:-.7,elbow_flex:.6,wrist_flex:1.25},gripperAngles:[-.174533,1.74533]},SO101_MODEL:{},createViewer:()=>pose=>frames.push(pose)});
 vm.runInContext(fs.readFileSync(__dirname+'/../manual-pose-guide.js','utf8')+'\nthis.guide=createManualPoseGuide;',ctx);
 return {get,frames,guide:ctx.guide(get,'pose')};
}
test('midpoint guide cancels route-home offsets to render URDF homing geometry, independent of live encoders',()=>{
 const f=fixture();f.guide.show('midpoint');const pose=f.frames.at(-1);
 assert.ok(Math.abs(pose.shoulder_lift-40.107)<.01);assert.ok(Math.abs(pose.elbow_flex+34.377)<.01);assert.ok(Math.abs(pose.wrist_flex+71.62)<.01);
 assert.match(f.get('pose-description').textContent,/upper arm upright.*forearm level/i);assert.match(f.get('pose-description').textContent,/not measured/i);
});
test('support guide shows measured pose without prescribing a new position and clears when hidden',()=>{
 const f=fixture(),pose={elbow_flex:12};f.guide.show('support',pose);assert.equal(f.frames.at(-1),pose);
 assert.match(f.get('pose-description').textContent,/keep.*current pose/i);f.guide.show(null);assert.equal(f.get('pose').hidden,true);
});
test('graphics failure retains the manual instructions',()=>{
 const get=id=>nodes[id]??=( {}),nodes={};const ctx=vm.createContext({SO101_ROUTE_SETTINGS:{home:{},gripperAngles:[0,1]},SO101_MODEL:{},createViewer(){throw Error('no graphics');}});
 vm.runInContext(fs.readFileSync(__dirname+'/../manual-pose-guide.js','utf8')+'\nthis.guide=createManualPoseGuide;',ctx);ctx.guide(get,'pose').show('midpoint');assert.match(nodes['pose-description'].textContent,/upper arm upright/);assert.equal(nodes['pose-canvas'].hidden,true);
});

test('support without readback never asks the user to copy the illustrative posture',()=>{
 const f=fixture();f.guide.show('support');assert.match(f.get('pose-description').textContent,/readback unavailable.*do not reposition.*torque is confirmed off/i);
 assert.doesNotMatch(f.get('pose-description').textContent,/position each joint/);
});
test('range capture explicitly distinguishes starting reference and skips wrist roll',()=>{
 const f=fixture();f.guide.show('range');assert.match(f.get('pose-description').textContent,/starting reference, not live feedback/i);assert.match(f.get('pose-description').textContent,/skip wrist roll/i);
});

test('reference geometry matches LeRobot upright upper arm and horizontal forearm diagram',()=>{
 const ctx=vm.createContext({document:{getElementById(){}}});
 for(const file of ['so101-route-settings.js','so101-tabletop-model.js','so101-viewer.js','manual-pose-guide.js'])vm.runInContext(fs.readFileSync(__dirname+'/../'+file,'utf8'),ctx);
 const positions=vm.runInContext(`(()=>{const pose=manualMidpointPose(),frames={base_link:transform([0,0,0],[0,0,0])};for(const [joint,parent,child,xyz,rpy,axis] of SO101_MODEL.joints){const angle=joint==='gripper'?GRIP_MIN+pose.gripper/100*(GRIP_MAX-GRIP_MIN):(HOME[joint]??0)+pose[joint]*DEGREES;frames[child]=multiply(multiply(frames[parent],transform(xyz,rpy)),rotate(axis,angle));}return Object.fromEntries(Object.entries(frames).map(([name,matrix])=>[name,matrix.slice(12,15)]));})()`,ctx);
 const upper=positions.upper_arm_link,elbow=positions.lower_arm_link,wrist=positions.wrist_link;
 assert.ok(elbow[2]-upper[2]>.10,'upper arm extends upward');assert.ok(Math.abs(wrist[2]-elbow[2])<.01,'forearm stays level');assert.ok(wrist[0]-elbow[0]>.12,'forearm points away from base');
});
