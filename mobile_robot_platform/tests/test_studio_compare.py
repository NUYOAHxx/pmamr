"""Exercise the ES comparison module against the actual Python step, offline."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]

SOLVER = """
import json, sys
from studio.drive import step
from studio.config import presets
print(json.dumps(presets()))
for line in sys.stdin:
    print(json.dumps(step(json.loads(line)), allow_nan=False))
"""

CHECK = r"""
import {spawn} from "node:child_process";
import assert from "node:assert/strict";
import {createInterface} from "node:readline";
import {readFileSync} from "node:fs";
const source = readFileSync("studio/static/compare.js").toString("base64");
const {snapshot, simulate, serialize, preset} = await import("data:text/javascript;base64,"+source);
const solver = spawn(process.argv[1], ["-B","-u","-c",process.argv[2]], {stdio:["pipe","pipe","inherit"]});
const lines = createInterface({input:solver.stdout})[Symbol.asyncIterator]();
const read = async () => JSON.parse((await lines.next()).value);
async function step(payload) {
  solver.stdin.write(JSON.stringify(payload)+"\n");
  return read();
}
try {
  const presets=await read();
  const scene={start:{x:1,y:2,yaw:3.1},obstacles:[]};
  const current={params:{...presets.diff,length:.85},scene};
  const history=preset("mixed");
  history.push({cmd:{vx:0,vy:0,wz:0,stop:true},dt:.05});
  const input=snapshot(current,history,"录制",presets);
  history[0].cmd.vx=0;
  scene.start.x=0;
  current.params.length=.81;
  assert.equal(input.scene.start.x,1);
  assert.equal(input.commands[0].cmd.vx,.35);
  assert.equal(input.commands.at(-1).cmd.stop,true);
  assert.ok(input.vehicles.every(p=>p.length===.85));
  let expectedTurn=0;
  const first=await simulate(input,async payload=>{
    const state=await step(payload);
    if (payload.params.drive==="diff") expectedTurn+=Math.abs(state.wz)*payload.dt;
    return state;
  });
  const second=await simulate(JSON.parse(serialize(first,"json")).input,step);
  assert.deepEqual(first,second);
  assert.ok(first.frames.every(frame=>frame.length===4 && frame.every(p=>p.t===frame[0].t)));
  assert.ok(first.rows.every(r=>r.min_clearance_m===null && !r.collision));
  assert.ok(expectedTurn>1 && Math.abs(first.rows[0].rotation_deg-expectedTurn*180/Math.PI)<1e-8);
  assert.ok(first.rows[1].distance_m>first.rows[0].distance_m);
  assert.equal(serialize(first,"csv").trim().split("\n").length,5);
  assert.match(serialize(first,"txt"),/不能据此计算导航成功率/);
  const lateral=await simulate(snapshot(current,preset("lateral"),"横移",presets),step);
  assert.equal(lateral.rows[0].distance_m,0);
  assert.ok(Math.abs(lateral.rows[0].ignored_vy_s-2.5)<1e-8);
  assert.ok(lateral.rows[1].distance_m>lateral.rows[3].distance_m);
  scene.obstacles=[{x:-1,y:2,yaw:0,length:.1,width:1}];
  current.params=presets.omni4;
  const hit=await simulate(snapshot(current,preset("straight"),"直行",presets),step);
  assert.ok(hit.rows.every(r=>r.collision && r.first_collision_s>0 && r.min_clearance_m===0));
  scene.obstacles[0].x=0;
  const overlap=await simulate(snapshot(current,history.slice(0,1),"重叠",presets),step);
  assert.ok(overlap.rows.every(r=>r.first_collision_s===0 && r.min_clearance_m<0));
  assert.equal(await simulate(input,step,()=>{},()=>true),null);
} finally {
  solver.stdin.end();
}
"""


@unittest.skipUnless(shutil.which("node"), "Node.js required for offline ES module checks")
class CompareTest(unittest.TestCase):
    def test_replay_with_studio_solver(self):
        result = subprocess.run(
            ["node", "--input-type=module", "-e", CHECK, sys.executable, SOLVER],
            cwd=ROOT, capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stderr[-1800:])


if __name__ == "__main__":
    unittest.main()
