import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion, humanoidRig, length, sub } from '../src/index.ts';
import { headmills } from '../src/moves/headmills.ts';

test('Headmills rolls across the upper back and head with independent scissor kicks and alternating low hands',()=>{
  let low=Infinity,high=0,crownLow=Infinity,crownHigh=0,backLow=Infinity,scissor=0;
  const hands=new Set<string>();
  for(let i=0;i<=256;i++){
    const t=headmills.duration*i/256,p=evaluateMotion(humanoidRig,headmills,t).result;
    const back=Math.min(p.markers.upperBack[1],p.markers.shoulderSideL[1],p.markers.shoulderSideR[1]);
    assert.ok(Math.min(back,p.joints.head.position[1]-.125)<.025);
    assert.ok(p.joints.head.position[1]>=.124);
    assert.equal(p.adjustments.length,0);
    for(const j of humanoidRig.joints){
      assert.ok(p.joints[j.id].position[1]>=-.002);
      if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
    }
    assert.ok(Object.values(p.markers).every(v=>v[1]>=-.002));
    assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>1);
    low=Math.min(low,p.joints.pelvis.position[1]);high=Math.max(high,p.joints.pelvis.position[1]);
    crownLow=Math.min(crownLow,p.markers.crown[1]);crownHigh=Math.max(crownHigh,p.markers.crown[1]);
    backLow=Math.min(backLow,back);
    scissor=Math.max(scissor,Math.abs(p.joints.ankleL.position[1]-p.joints.ankleR.position[1]));
    for(const side of ['L','R'])if(p.markers['palm'+side][1]<.03)hands.add(side);
  }
  assert.ok(low<.25&&high>.65);
  assert.ok(crownHigh-crownLow>.18&&backLow<.006);
  assert.ok(scissor>.7);
  assert.deepEqual(hands,new Set(['L','R']));
});

test('Headmills closes the authored rolling loop without a discontinuity',()=>{
  const before=evaluateMotion(humanoidRig,headmills,headmills.duration-1e-7).result;
  const after=evaluateMotion(humanoidRig,headmills,1e-7).result;
  for(const j of humanoidRig.joints)assert.ok(length(sub(before.joints[j.id].position,after.joints[j.id].position))<.001);
});
