import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion, flare, humanoidRig, length, sub, add, scale, dot, axisAngle, rotate, Y, Z, constrainPose } from '../src/index.ts';
const rig=humanoidRig;
test('Flare maintains alternating planted palms and airborne, straddled legs throughout its loop',()=>{
  const supportCounts=new Set<string>();
  const pelvisHeights:number[]=[];
  for(let i=0;i<=240;i++){
    const time=flare.duration*i/240;
    const frame=evaluateMotion(rig,flare,time),p=frame.result;
    const contacts=frame.sample.contacts.map(t=>t.marker).sort().join(',');
    supportCounts.add(contacts);
    assert.ok(frame.ik?.converged,JSON.stringify({time,residuals:frame.ik?.residuals}));
    pelvisHeights.push(p.joints.pelvis.position[1]);
    // A point contact alone can converge while the hand intersects the floor.
    for(const side of ['L','R']){
      assert.ok(p.markers['fingertips'+side][1]>.005,JSON.stringify({time,side,fingertip:p.markers['fingertips'+side]}));
      if(frame.sample.contacts.some(c=>c.marker==='palm'+side)){
        const normal=rotate(p.joints['hand'+side].rotation,Z);
        assert.ok(normal[1]<-Math.cos(8*Math.PI/180),JSON.stringify({time,side,normal}));
        assert.ok(p.pose.joints['elbow'+side].flexion<30,JSON.stringify({time,side,elbow:p.pose.joints['elbow'+side].flexion}));
      }
    }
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
  assert.ok(Math.max(...pelvisHeights)-Math.min(...pelvisHeights)>.12,'pelvis rises during single-hand sweeps');
});
test('Flare sweeps the leg straddle through all quadrants and lifts each non-supporting hand',()=>{
  const phase=[0,.4,.8,1.2].map(t=>evaluateMotion(rig,flare,t).result);
  const direction=phase.map(p=>sub(scale(add(p.joints.ankleL.position,p.joints.ankleR.position),.5),p.joints.pelvis.position));
  for(let i=0;i<4;i++){
    const actual=[direction[i][0],0,direction[i][2]] as const;
    const expected=rotate(axisAngle(Y,40+90*i),Z);
    // Judge direction independently of the taller vertical kick.
    assert.ok(length(actual)>.22&&dot(actual,expected)/length(actual)>.75,JSON.stringify({i,actual,expected}));
  }
  assert.ok(phase[1].markers.palmL[1]>.2);
  assert.ok(phase[3].markers.palmR[1]>.2);
  // The active arm approaches full extension during each single-hand sweep.
  assert.ok(phase[1].pose.joints.elbowR.flexion<30);
  assert.ok(phase[3].pose.joints.elbowL.flexion<30);
});
test('Flare alternates a near-vertical high kick with a low forward leg over elevated hips',()=>{
  const peaks=[0,flare.duration/2].map(t=>evaluateMotion(rig,flare,t).result);
  for(const [i,p] of peaks.entries()){
    const high=p.joints[i===0?'ankleL':'ankleR'].position;
    const low=p.joints[i===0?'ankleR':'ankleL'].position;
    const pelvis=p.joints.pelvis.position;
    assert.ok(pelvis[1]>.25);
    assert.ok(high[1]>p.markers.crown[1]+.25);
    assert.ok(high[1]-low[1]>.6);
    assert.ok(low[1]-pelvis[1]<.2);
    assert.ok(Math.hypot(low[0]-pelvis[0],low[2]-pelvis[2])>.6);
  }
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
