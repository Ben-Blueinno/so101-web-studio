const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const source = name => fs.readFileSync(path.join(__dirname,"..",name+".js"),"utf8");
// Run the numerical kernel in Node's primary realm, as the planner unit tests
// do. Crossing a vm proxy for Math.sin at each packed vertex dominates runtime.
const pure = Function(["so101-route-settings","so101-tabletop-model","so101-viewer","bench-geometry","bench-planner"]
  .map(source).join("\n") + "\nreturn {SO101_ROUTE_SETTINGS,SO101_MODEL,DROOP_BAND_DEG,DROOP_BAND_TICKS,droopBandDeg,droopBandTicks,defaultBenchRegistration,benchFreeze,benchRawPose,benchCanonical,benchRawCorridorAllows,BENCH_TICK_RAD,BENCH_DEG_RAD,buildBenchPlan,validateBenchPlan,createBenchGeometry};")();

function loadBench(ctx, {matched = false, packetFeedback = false} = {}) {
  Object.assign(ctx,pure);
  // Keep the actual dataset and geometry independent of unrelated test UI stubs.
  vm.runInContext("const {SO101_MODEL,SO101_ROUTE_SETTINGS}=this;" + source("bench-runtime"),ctx);
  if (matched || packetFeedback) {
    ctx.startMatched = matched;
    ctx.providePackets = packetFeedback;
    vm.runInContext(`
      const originalBenchRuntime = createBenchRuntime;
      createBenchRuntime = arm => {
        const bench = originalBenchRuntime(arm);
        if (startMatched) bench.confirmMatch();
        if (providePackets) {
          let positions = arm.bus.positions;
          // A synthetic bus has no packet decoder. Supply the same per-packet
          // receipt metadata as ServoSerial.positions, including on injected reads.
          const synthesized = new WeakSet();
          const wrap = fn => async (...args) => {
            const pose = await fn.apply(arm.bus,args);
            for (const j of SERIAL_JOINTS) {
              arm.bus.feedback ??= {};
              const previous = arm.bus.feedback[j], supplied = previous && !synthesized.has(previous);
              arm.bus.feedback[j] = {...previous,sampled_at:supplied ? (previous.sampled_at ?? performance.now()) : performance.now(),
                position_raw:pose[j],status:previous?.status ?? 0};
              synthesized.add(arm.bus.feedback[j]);
            }
            return pose;
          };
          let wrapped = wrap(positions);
          Object.defineProperty(arm.bus,"positions",{configurable:true,get:()=>wrapped,set:fn=>{wrapped=wrap(fn);}});
        }
        return bench;
      };`,ctx);
  }
}

// Legacy controller tests supply an already-reviewed connection, while the
// dedicated recorded-case integration tests exercise the first-use handshake.
function reviewedAPI(api) {
  const fingerprints = new Map();
  return new Proxy(api,{get(target,key){
    if(key!=="request")return target[key];
    return async (action,data={})=>{
      if(action==="open-pose-run") data={profile_fingerprint:fingerprints.get(data.label),...data};
      const r=await target.request(action,data);
      if(action==="open-pose-prepare")fingerprints.set(data.label,r.profile_fingerprint);
      return r;
    };
  }});
}
module.exports = {loadBench,reviewedAPI,pure};
