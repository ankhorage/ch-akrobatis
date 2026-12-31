import test from 'node:test';
import assert from 'node:assert/strict';
import { axisAngle, evaluateMotion, humanoidRig, length, rotate, sub, Y, Z, ZERO } from '../src/index.ts';
import { twoThousand } from '../src/moves/2000.ts';
import type { Vec3 } from '../src/index.ts';

const near=(a:Vec3,b:Vec3,tolerance=1e-8)=>assert.ok(length(sub(a,b))<tolerance,JSON.stringify({a,b}));

test('2000 keeps both stacked palms on the common spin axis with extended support arms',()=>{
  const initial=evaluateMotion(humanoidRig,twoThousand,0).result;
  for(let i=0;i<=64;i++){
    const t=twoThousand.duration*i/64;
    const frame=evaluateMotion(humanoidRig,twoThousand,t);
    const pose=frame.result;
    assert.deepEqual(frame.sample.contacts.map(c=>c.marker),['palmR','palmL']);
    assert.ok(frame.ik?.converged);
    near(pose.markers.palmR,ZERO);
    near(pose.markers.palmL,[0,.05,0]);
    for(const side of ['L','R']){
      near(rotate(pose.joints['hand'+side].rotation,Z),[0,-1,0]);
      assert.ok(pose.pose.joints['elbow'+side].flexion<15);
      assert.ok(pose.markers['fingertips'+side][1]>.02);
      assert.ok(pose.joints['ankle'+side].position[1]>pose.joints.pelvis.position[1]+.15);
    }
    assert.ok(pose.markers.crown[1]>.25);
    assert.ok(pose.joints.pelvis.position[1]>.9);
    assert.equal(pose.adjustments.length,0);
    const yaw=axisAngle(Y,360*i/64);
    for(const id of ['pelvis','thorax','head','shoulderR','elbowR','wristR','shoulderL','elbowL','wristL']){
      near(pose.joints[id].position,rotate(yaw,initial.joints[id].position));
    }
    for(const j of humanoidRig.joints){
      assert.ok(pose.joints[j.id].position[1]>=-1e-8);
      if(j.parent!==null)assert.ok(Math.abs(length(sub(pose.joints[j.id].position,pose.joints[j.parent].position))-length(j.offset))<1e-8);
    }
  }
});

test('2000 alternates leg extensions, gathers them and closes its loop without a jump',()=>{
  const closed=evaluateMotion(humanoidRig,twoThousand,0).result;
  const right=evaluateMotion(humanoidRig,twoThousand,.3).result;
  const left=evaluateMotion(humanoidRig,twoThousand,.9).result;
  assert.ok(right.pose.joints.hipR.abduction>45&&right.pose.joints.hipL.abduction<10);
  assert.ok(left.pose.joints.hipL.abduction>45&&left.pose.joints.hipR.abduction<10);
  assert.ok(length(sub(right.joints.ankleL.position,right.joints.ankleR.position))>length(sub(closed.joints.ankleL.position,closed.joints.ankleR.position))+.4);
  const end=evaluateMotion(humanoidRig,twoThousand,twoThousand.duration-1e-8).result;
  for(const j of humanoidRig.joints)near(closed.joints[j.id].position,end.joints[j.id].position,1e-6);
});
