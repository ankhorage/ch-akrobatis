import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion, flare, humanoidRig, length, sub, add, scale, dot, axisAngle, rotate, Y, Z, constrainPose } from '../src/index.ts';
const rig=humanoidRig;
test('Flare maintains alternating planted palms and airborne, straddled legs throughout its loop',()=>{
  const supportCounts=new Set<string>();
  for(let i=0;i<=64;i++){
    const time=flare.duration*i/64;
    const frame=evaluateMotion(rig,flare,time),p=frame.result;
    const contacts=frame.sample.contacts.map(t=>t.marker).sort().join(',');
    supportCounts.add(contacts);
    assert.ok(frame.ik?.converged,JSON.stringify({time,residuals:frame.ik?.residuals}));
    for(const r of frame.ik!.residuals) assert.ok(r.distance<=.0005,JSON.stringify({time,r}));
    for(const id of ['pelvis','head','elbowL','elbowR','wristL','wristR','handL','handR','ankleL','ankleR']){
      assert.ok(p.joints[id].position[1]>=-.002,JSON.stringify({time,id,p:p.joints[id].position}));
    }
    for(const id of ['crown','heelL','heelR','ballOfFootL','ballOfFootR','toeTipL','toeTipR']){
      assert.ok(p.markers[id][1]>.03,JSON.stringify({time,id,p:p.markers[id]}));
    }
    assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>1,JSON.stringify({time,legs:length(sub(p.joints.ankleL.position,p.joints.ankleR.position))}));
    assert.equal(constrainPose(rig,p.pose).adjustments.length,0);
    for(const j of rig.joints)if(j.parent!==null){
      assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
    }
  }
  assert.deepEqual(supportCounts,new Set(['palmL,palmR','palmR','palmL']));
});
test('Flare sweeps the leg straddle through all quadrants and lifts each non-supporting hand',()=>{
  const phase=[0,.4,.8,1.2].map(t=>evaluateMotion(rig,flare,t).result);
  const direction=phase.map(p=>sub(scale(add(p.joints.ankleL.position,p.joints.ankleR.position),.5),p.joints.pelvis.position));
  for(let i=0;i<4;i++){
    const actual=[direction[i][0],0,direction[i][2]] as const;
    const expected=rotate(axisAngle(Y,40+90*i),Z);
    assert.ok(dot(actual,expected)>.35,JSON.stringify({i,actual,expected}));
  }
  assert.ok(phase[1].markers.palmL[1]>.2);
  assert.ok(phase[3].markers.palmR[1]>.2);
});
test('Flare is continuous at the support switches and at the loop seam',()=>{
  for(const t of [0,.1,.7,.9,1.5]){
    const before=evaluateMotion(rig,flare,t-1e-6).result;
    const after=evaluateMotion(rig,flare,t+1e-6).result;
    for(const j of rig.joints){
      const distance=length(sub(before.joints[j.id].position,after.joints[j.id].position));
      assert.ok(distance<.006,JSON.stringify({t,joint:j.id,distance}));
    }
  }
});
