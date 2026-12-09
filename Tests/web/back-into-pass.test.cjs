// SPDX-License-Identifier: Apache-2.0
const test=require('node:test');
const assert=require('node:assert/strict');
const b=require('../../Shared/AgOpenWeb.RemoteServer/wwwroot/back-into-pass.js');
const sample=(changes={})=>({status:'ready',context:8,track:'North AB',pass:2,
  lineE:0,lineN:-200,lineHeading:0,tractorE:0,tractorN:26.65,tractorHeading:0,
  toolE:-.314,toolN:20,toolHeading:3*Math.PI/180,speed:.85,reverse:true,
  wheelbase:3,rearToHitch:.65,hitchToAxle:6,axleToWork:0,...changes});
test('backs from either side if the setup fits and refuses the short setup',()=>{
  const s=sample(), t=b.lockPass(s,0,0), a=b.assess(s,t);
  assert.equal(a.state,'fit');
  assert.ok(a.plan.first<20 && a.plan.first>5);
  assert.equal(b.assess(sample({toolN:5}),t).state,'no-room');
  assert.equal(b.assess(sample({toolN:17}),t).state,'no-room');
  assert.ok(Math.abs(a.plan.end)<=.05);
  assert.ok(Math.abs(a.plan.tractorEnd)+a.plan.tractorResidual<=.05);
  const mirror=b.assess(sample({toolE:.314,toolHeading:-s.toolHeading}),t);
  assert.equal(mirror.state,'fit');
  assert.ok(Math.abs(mirror.plan.first-a.plan.first)<1e-8);
});
test('nominal selected pass stays pinned when host pass snaps',()=>{
  const s=sample(), t=b.lockPass(s,0,0);
  const a=b.assess(sample({pass:3,lineE:6}),t);
  assert.equal(a.state,'fit');
  assert.equal(t.pass,2);
  assert.equal(a.m.error,-.314);
  assert.equal(b.assess(sample({context:9}),t).state,'changed');
  assert.equal(b.assess(sample({rearToHitch:.8}),t).state,'changed');
  assert.equal(b.lockPass(s,5,0),null);
});
test('rejects unsafe or outdated observations and does not promise a clear path',()=>{
  const s=sample(), t=b.lockPass(s,0,0);
  for(const st of ['stale','manual-only','pose-mismatch','implement-heading'])
    assert.deepEqual(b.assess({status:st},t),{state:st});
  assert.equal(b.assess(sample({reverse:false}),t).state,'forward');
  assert.equal(b.assess(sample({speed:1.25}),t).state,'speed');
  assert.equal(b.assess(sample({toolHeading:.23}),t).state,'pull-forward');
  assert.equal(b.assess(sample({toolN:-1}),t).state,'past');
  assert.equal(b.assess(sample({toolN:.08,toolE:0,toolHeading:0}),t).state,'at-mark');
  assert.equal(b.assess(sample({toolN:.08}),t).state,'not-aligned');
});
test('selects forward direction from tractor body, not recorded AB direction',()=>{
  const s=sample({lineHeading:Math.PI});
  const t=b.lockPass(s,0,0);
  assert.ok(Math.abs(t.dir-2*Math.PI)<1e-12);
  assert.equal(b.assess(s,t).state,'fit');
});

test('never reports lined up when only one axle or one heading is centered', () => {
  const s=sample(), t=b.lockPass(s,0,0);
  const atMark={toolN:.08,toolE:0,tractorE:0,toolHeading:0,tractorHeading:0};
  for (const bad of [
    {tractorE:.08},
    {toolE:-.08},
    {tractorHeading:2.3*Math.PI/180,toolHeading:1.1*Math.PI/180},
    {toolHeading:-2.3*Math.PI/180,tractorHeading:-1.1*Math.PI/180},
  ]) assert.equal(b.assess(sample({...atMark,...bad}),t).state,'not-aligned');
  assert.equal(b.assess(sample({...atMark,tractorE:.025,toolE:-.025}),t).state,'at-mark');
  const offLine=b.assess(sample({...atMark,toolN:20,tractorE:.10}),t);
  assert.notEqual(offLine.state,'lined-up');
  assert.notEqual(offLine.state,'fit');
});

test('uncertain low-speed direction keeps the start mark while waiting for proof', () => {
  const s=sample(), target=b.lockPass(s,0,0);
  assert.equal(b.assess(sample({speed:.3,reverse:false,motionPending:true}),target).state,'direction-pending');
  assert.equal(b.assess(sample({speed:.3,reverse:false,motionPending:false}),target).state,'forward');
  assert.equal(b.assess(sample({speed:.85,reverse:true,motionPending:false}),target).state,'fit');
});
