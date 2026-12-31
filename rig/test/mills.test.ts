import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion,humanoidRig,length,sub,dot,rotate } from '../src/index.ts';
import { nutcrackers } from '../src/moves/nutcrackers.ts';
import { barrelMills } from '../src/moves/barrel-mills.ts';

const rig=humanoidRig;

for(const move of [nutcrackers,barrelMills]){
  test(move.id+' sweeps across its back, shoulders and crown during each continuous roll',()=>{
    const supports=new Set<string>();
    const first=evaluateMotion(rig,move,0).result;
    for(let i=0;i<=256;i++){
      const time=move.duration*i/256;
      const frame=evaluateMotion(rig,move,time),p=frame.result;
      if(frame.sample.contacts.length){
        assert.equal(frame.sample.contacts.length,1);
        assert.ok(frame.ik?.converged);
        const marker=frame.sample.contacts[0].marker!;
        supports.add(marker);
        assert.ok(length(p.markers[marker])<1e-8);
      }
      assert.ok(p.joints.head.position[1]>=.122,JSON.stringify({time,head:p.joints.head.position}));
      for(const j of rig.joints){
        assert.ok(p.joints[j.id].position[1]>=-.003,JSON.stringify({time,joint:j.id,position:p.joints[j.id].position}));
        if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
      }
      for(const [marker,pos] of Object.entries(p.markers)){
        assert.ok(pos[1]>=-.003,JSON.stringify({time,marker,pos}));
      }
      assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>.85,JSON.stringify({time}));
      assert.equal(p.adjustments.length,0);
    }
    assert.deepEqual([...supports],['upperBack','shoulderSideR','crown','shoulderSideL']);
    assert.ok(evaluateMotion(rig,move,move.duration*.5).result.joints.pelvis.position[1]>first.joints.pelvis.position[1]+.45);
    const a=evaluateMotion(rig,move,move.duration*.25).result;
    const b=evaluateMotion(rig,move,move.duration*.75).result;
    assert.ok(a.joints.ankleL.position[1]-a.joints.ankleR.position[1]>.6);
    assert.ok(b.joints.ankleR.position[1]-b.joints.ankleL.position[1]>.6);
    const times=new Set([0,...move.contacts!.flatMap(c=>[c.from,c.to])]);
    for(const t of times){
      const before=evaluateMotion(rig,move,t-1e-7).result;
      const after=evaluateMotion(rig,move,t+1e-7).result;
      for(const j of rig.joints){
        assert.ok(length(sub(before.joints[j.id].position,after.joints[j.id].position))<.0001,JSON.stringify({t,joint:j.id}));
      }
    }
  });
}

test('Nutcrackers holds both hands over the pelvis rather than using the palms as support',()=>{
  for(let i=0;i<32;i++){
    const p=evaluateMotion(rig,nutcrackers,nutcrackers.duration*i/32).result;
    for(const side of ['L','R'])assert.ok(length(sub(p.markers['palm'+side],p.joints.pelvis.position))<.16);
    assert.ok(length(sub(p.markers.palmL,p.markers.palmR))<.1);
  }
});

test('Barrel Mills holds rounded free arms at chest level rather than at the pelvis',()=>{
  for(let i=0;i<32;i++){
    const p=evaluateMotion(rig,barrelMills,barrelMills.duration*i/32).result;
    const front=rotate(p.joints.thorax.rotation,[0,0,1]);
    for(const side of ['L','R']){
      const hand=sub(p.markers['palm'+side],p.joints.thorax.position);
      assert.ok(dot(hand,front)>.2);
      assert.ok(length(sub(p.markers['palm'+side],p.joints.pelvis.position))>.45);
      assert.ok(p.pose.joints['elbow'+side].flexion>95);
    }
    assert.ok(length(sub(p.joints.elbowL.position,p.joints.elbowR.position))>.6);
    assert.ok(length(sub(p.markers.palmL,p.markers.palmR))>.2);
  }
});
