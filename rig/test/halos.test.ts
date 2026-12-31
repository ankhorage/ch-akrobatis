import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion,humanoidRig,length,sub } from '../src/index.ts';
import { halos } from '../src/moves/halos.ts';

test('Halos rolls across the rounded head with low alternating palms and elevated hips',()=>{
  const hands=new Set<string>();let crownLow=Infinity,crownHigh=0,scissor=0,tilt=0;
  for(let i=0;i<=256;i++){
    const t=halos.duration*i/256,frame=evaluateMotion(humanoidRig,halos,t),p=frame.result;
    assert.equal(frame.sample.contacts.length,0); // not a fixed crown spin
    assert.ok(Math.abs(p.joints.head.position[1]-.125)<.008);
    assert.ok(p.joints.pelvis.position[1]>.5);
    assert.equal(p.adjustments.length,0);
    for(const j of humanoidRig.joints){
      assert.ok(p.joints[j.id].position[1]>=-.002);
      if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
    }
    assert.ok(Object.values(p.markers).every(v=>v[1]>=-.002));
    assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>.8);
    for(const side of ['L','R'])if(p.markers['palm'+side][1]<.03)hands.add(side);
    crownLow=Math.min(crownLow,p.markers.crown[1]);crownHigh=Math.max(crownHigh,p.markers.crown[1]);
    scissor=Math.max(scissor,Math.abs(p.joints.ankleL.position[1]-p.joints.ankleR.position[1]));
    tilt=Math.max(tilt,Math.hypot(p.joints.pelvis.position[0]-p.joints.head.position[0],p.joints.pelvis.position[2]-p.joints.head.position[2]));
  }
  assert.deepEqual(hands,new Set(['L','R']));
  assert.ok(crownHigh-crownLow>.04&&scissor>.6&&tilt>.22);
});
test('Halos closes the rolling loop without a discontinuity',()=>{
  const a=evaluateMotion(humanoidRig,halos,halos.duration-1e-7).result,b=evaluateMotion(humanoidRig,halos,1e-7).result;
  for(const j of humanoidRig.joints)assert.ok(length(sub(a.joints[j.id].position,b.joints[j.id].position))<.001);
});
