import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion, humanoidRig, length, sub, ZERO } from '../src/index.ts';
import { headmills } from '../src/moves/headmills.ts';

const rig=humanoidRig;

test('Headmills rotates through upper-back and crown support without leaving the floor during the roll',()=>{
  const contacts=new Set<string>();
  for(let i=0;i<=128;i++){
    const time=headmills.duration*i/128;
    const frame=evaluateMotion(rig,headmills,time),p=frame.result;
    const expected=frame.sample.time<.105||frame.sample.time>=1.015?'upperBack':
      frame.sample.time>=.42&&frame.sample.time<.70?'crown':'roll';
    if(expected==='roll'){
      assert.equal(frame.sample.contacts.length,0);
      assert.ok(Math.min(p.markers.upperBack[1],p.joints.head.position[1]-.125)<.006);
    }else{
      assert.equal(frame.sample.contacts.length,1);
      assert.equal(frame.sample.contacts[0].marker,expected);
      assert.ok(frame.ik?.converged);
      assert.ok(length(sub(p.markers[expected],ZERO))<1e-8);
    }
    contacts.add(expected);
    assert.ok(p.joints.head.position[1]>=.123,JSON.stringify({time,head:p.joints.head.position}));
    for(const j of rig.joints){
      assert.ok(p.joints[j.id].position[1]>=-.002,JSON.stringify({time,joint:j.id}));
      if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
    }
    for(const [id,pos] of Object.entries(p.markers)){
      assert.ok(pos[1]>=-.002,JSON.stringify({time,id,pos}));
    }
    for(const id of ['heelL','heelR','ballOfFootL','ballOfFootR','toeTipL','toeTipR']){
      assert.ok(p.markers[id][1]>.08,JSON.stringify({time,id,pos:p.markers[id]}));
    }
    assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>1.1);
    assert.equal(p.adjustments.length,0);
  }
  assert.deepEqual(contacts,new Set(['upperBack','roll','crown']));
});

test('Headmills raises the pelvis onto the crown, reaches toward the head, and completes a full turn',()=>{
  const back=evaluateMotion(rig,headmills,0).result;
  const inverted=evaluateMotion(rig,headmills,headmills.duration/2).result;
  assert.ok(back.joints.pelvis.position[1]<.23);
  assert.ok(inverted.joints.pelvis.position[1]>.65);
  assert.ok(inverted.markers.upperBack[1]>.3);
  assert.ok(back.markers.palmL[1]>.40&&back.markers.palmR[1]>.40);
  assert.ok(inverted.markers.palmL[1]<.16&&inverted.markers.palmR[1]<.16);
  assert.ok(Math.abs(inverted.joints.ankleL.position[1]-inverted.joints.ankleR.position[1])>.35);
  const yawIndex=headmills.channels.findIndex(c=>c.kind==='rootRotation'&&c.space==='world'&&c.axis[1]===1)+1;
  assert.ok(yawIndex>0);
  assert.equal(headmills.matrix[0][yawIndex],0);
  assert.equal(headmills.matrix.at(-1)![yawIndex],360);
  for(let i=1;i<headmills.matrix.length;i++)assert.ok(headmills.matrix[i][yawIndex]>headmills.matrix[i-1][yawIndex]);
});

test('Headmills rolls continuously at both support transfers and the loop seam',()=>{
  for(const t of [0,.105,.42,.70,1.015]){
    const before=evaluateMotion(rig,headmills,t-1e-7).result;
    const after=evaluateMotion(rig,headmills,t+1e-7).result;
    for(const j of rig.joints){
      assert.ok(length(sub(before.joints[j.id].position,after.joints[j.id].position))<.001,JSON.stringify({t,joint:j.id}));
    }
  }
});
