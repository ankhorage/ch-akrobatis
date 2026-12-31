import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion,humanoidRig,length,sub,dot,rotate } from '../src/index.ts';
import { nutcrackers } from '../src/moves/nutcrackers.ts';
import { barrelMills } from '../src/moves/barrel-mills.ts';

const rig=humanoidRig;
for(const move of [nutcrackers,barrelMills]){
  test(move.id+' rolls across the back and side of the head without a fixed crown pivot',()=>{
    let backLow=Infinity,crownLow=Infinity,crownHigh=0,spread=0,low=Infinity,high=0,scissor=0;
    for(let i=0;i<=256;i++){
      const t=move.duration*i/256,frame=evaluateMotion(rig,move,t),p=frame.result;
      assert.equal(frame.sample.contacts.length,0);
      const back=Math.min(p.markers.upperBack[1],p.markers.shoulderSideL[1],p.markers.shoulderSideR[1]);
      assert.ok(Math.min(back,p.joints.head.position[1]-.125)<.008);
      assert.ok(p.joints.head.position[1]>=.124);
      for(const j of rig.joints){
        assert.ok(p.joints[j.id].position[1]>=-.003);
        if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
      }
      for(const v of Object.values(p.markers))assert.ok(v[1]>=-.003);
      assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>1.1);
      assert.equal(p.adjustments.length,0);
      backLow=Math.min(backLow,back);crownLow=Math.min(crownLow,p.markers.crown[1]);crownHigh=Math.max(crownHigh,p.markers.crown[1]);
      spread=Math.max(spread,length(sub(p.joints.ankleL.position,p.joints.ankleR.position)));
      scissor=Math.max(scissor,Math.abs(p.joints.ankleL.position[1]-p.joints.ankleR.position[1]));
      low=Math.min(low,p.joints.pelvis.position[1]);high=Math.max(high,p.joints.pelvis.position[1]);
    }
    assert.ok(backLow<.006&&crownHigh-crownLow>.025&&spread>1.3&&scissor>.4&&high-low>.08);
    const a=evaluateMotion(rig,move,move.duration-1e-7).result,b=evaluateMotion(rig,move,1e-7).result;
    for(const j of rig.joints)assert.ok(length(sub(a.joints[j.id].position,b.joints[j.id].position))<.001);
  });
}

test('Nutcrackers keeps both palms together at the pelvis, without using them for support',()=>{
  for(let i=0;i<64;i++){
    const p=evaluateMotion(rig,nutcrackers,nutcrackers.duration*i/64).result;
    for(const side of ['L','R']){
      assert.ok(length(sub(p.markers['palm'+side],p.joints.pelvis.position))<.23);
      assert.ok(p.markers['palm'+side][1]>.15);
    }
    assert.ok(length(sub(p.markers.palmL,p.markers.palmR))<.1);
  }
});

test('Barrel Mills holds rounded free arms in front of the chest, not on the pelvis',()=>{
  for(let i=0;i<64;i++){
    const p=evaluateMotion(rig,barrelMills,barrelMills.duration*i/64).result;
    const front=rotate(p.joints.thorax.rotation,[0,0,1]);
    for(const side of ['L','R']){
      const hand=sub(p.markers['palm'+side],p.joints.thorax.position);
      assert.ok(dot(hand,front)>.2);
      assert.ok(length(sub(p.markers['palm'+side],p.joints.pelvis.position))>.35);
      assert.ok(p.pose.joints['elbow'+side].flexion>95);
      assert.ok(p.markers['palm'+side][1]>.12);
    }
    assert.ok(length(sub(p.joints.elbowL.position,p.joints.elbowR.position))>.6);
    assert.ok(length(sub(p.markers.palmL,p.markers.palmR))>.2);
  }
});
