import test from 'node:test';
import assert from 'node:assert/strict';
import { airflare, axisAngle, constrainPose, evaluateMotion, humanoidRig, length, rotate, sub, dot, add, scale, Y, Z } from '../src/index.ts';

const rig=humanoidRig;

test('Airflare alternates fixed single-palm supports and has two contact-free flights',()=>{
  const supports=new Set<string>();
  for(let i=0;i<=128;i++){
    const time=airflare.duration*i/128, frame=evaluateMotion(rig,airflare,time), p=frame.result;
    const expected=time%airflare.duration<.25||time%airflare.duration>=1.35?'palmR':time%airflare.duration>=.55&&time%airflare.duration<1.05?'palmL':'';
    assert.equal(frame.sample.contacts.map(c=>c.marker).join(','),expected);
    supports.add(expected);
    if(expected){
      assert.ok(frame.ik?.converged,JSON.stringify({time,residuals:frame.ik?.residuals}));
      assert.ok(length(sub(p.markers[expected],expected==='palmR'?[.24,0,0]:[-.24,0,0]))<=.0005);
      assert.ok(p.markers[expected==='palmR'?'palmL':'palmR'][1]>.15);
    }else{
      assert.equal(frame.ik,undefined);
      for(const id of ['palmL','palmR']) assert.ok(p.markers[id][1]>=-.001,JSON.stringify({time,id,p:p.markers[id]}));
    }
    for(const j of rig.joints){
      assert.ok(p.joints[j.id].position[1]>=-.002,JSON.stringify({time,joint:j.id,p:p.joints[j.id].position}));
      if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
    }
    for(const [id,pos] of Object.entries(p.markers)){
      assert.ok(pos[1]>=-.002,JSON.stringify({time,id,pos}));
    }
    assert.ok(p.markers.crown[1]>.15);
    assert.ok(Math.min(p.joints.ankleL.position[1],p.joints.ankleR.position[1])>p.joints.pelvis.position[1]+.15);
    assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>1);
    assert.equal(constrainPose(rig,p.pose).adjustments.length,0);
  }
  assert.deepEqual(supports,new Set(['palmR','','palmL']));
  for(const time of [.4,1.2]){
    const p=evaluateMotion(rig,airflare,time).result;
    assert.ok(Object.values(p.markers).every(v=>v[1]>.25));
  }
});

test('Airflare sweeps the elevated straddle through a full revolution',()=>{
  for(let i=0;i<4;i++){
    const p=evaluateMotion(rig,airflare,.4*i).result;
    const dir=sub(scale(add(p.joints.ankleL.position,p.joints.ankleR.position),.5),p.joints.pelvis.position);
    assert.ok(dot(dir,rotate(axisAngle(Y,90*i),scale(Z,-1)))>.2);
  }
});

test('Airflare has continuous joint positions at release, catch and loop boundaries',()=>{
  for(const t of [0,.25,.55,1.05,1.35]){
    const a=evaluateMotion(rig,airflare,t-1e-6).result;
    const b=evaluateMotion(rig,airflare,t+1e-6).result;
    for(const j of rig.joints){
      assert.ok(length(sub(a.joints[j.id].position,b.joints[j.id].position))<.002,JSON.stringify({t,joint:j.id}));
    }
  }
});
