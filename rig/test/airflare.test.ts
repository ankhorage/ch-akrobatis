import test from 'node:test';
import assert from 'node:assert/strict';
import { airflare, constrainPose, evaluateMotion, humanoidRig, length, rotate, sub, Z } from '../src/index.ts';

const rig=humanoidRig;

test('Airflare transfers from both hands to left support, flies, catches on the right and replants',()=>{
  const supports=new Set<string>();
  let previousPelvis:readonly [number,number,number]|undefined;
  for(let i=0;i<=360;i++){
    const time=airflare.duration*i/360,frame=evaluateMotion(rig,airflare,time),p=frame.result,t=frame.sample.time;
    // The orbit must remain compact and must not snap back after the catch.
    const pelvis=p.joints.pelvis.position;
    assert.ok(Math.hypot(pelvis[0],pelvis[2])<.75,JSON.stringify({t,pelvis}));
    if(previousPelvis)assert.ok(length(sub(pelvis,previousPelvis))/(airflare.duration/360)<3.5,JSON.stringify({t,pelvis}));
    previousPelvis=pelvis;
    const expected=[...(t<.96||t>=1.76?['palmL']:[]),...(t<.36||t>=1.2?['palmR']:[])].join(',');
    assert.equal(frame.sample.contacts.map(c=>c.marker).sort().join(','),expected);
    supports.add(expected);
    if(expected){
      assert.ok(frame.ik?.converged,JSON.stringify({t,residuals:frame.ik?.residuals}));
      for(const c of frame.sample.contacts){
        assert.ok(c.marker);
        assert.ok(length(sub(p.markers[c.marker],c.target))<=.00025);
        assert.ok(-rotate(p.joints['hand'+c.marker.at(-1)].rotation,Z)[1]>Math.cos(10*Math.PI/180));
        const palm=p.markers[c.marker];
        assert.ok(Math.hypot(pelvis[0]-palm[0],pelvis[2]-palm[2])<.55,JSON.stringify({t,pelvis,palm}));
      }
    }else assert.equal(frame.ik,undefined);
    for(const j of rig.joints){
      assert.ok(p.joints[j.id].position[1]>=-.002,JSON.stringify({t,joint:j.id}));
      if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
    }
    for(const [id,v] of Object.entries(p.markers))assert.ok(v[1]>=-.002,JSON.stringify({t,id,v}));
    assert.ok(p.joints.head.position[1]>.215);
    assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>.8);
    assert.equal(constrainPose(rig,p.pose).adjustments.length,0);
  }
  assert.deepEqual(supports,new Set(['palmL,palmR','palmL','','palmR']));
  const flight=evaluateMotion(rig,airflare,1.08).result;
  assert.ok(Object.values(flight.markers).every(v=>v[1]>.12));
});

test('Airflare alternates predominantly straight support arms and swings the unplanted arm through the flight',()=>{
  for(const [time,side] of [[.54,'L'],[.72,'L'],[.9,'L'],[1.26,'R'],[1.44,'R'],[1.62,'R']] as const){
    const p=evaluateMotion(rig,airflare,time).result;
    assert.ok(p.pose.joints['elbow'+side].flexion<25);
    assert.ok(p.joints.pelvis.position[1]>p.joints.head.position[1]+.25);
  }
  const a=evaluateMotion(rig,airflare,.9).result;
  const b=evaluateMotion(rig,airflare,1.26).result;
  assert.ok(a.markers.palmR[1]>.3);
  assert.ok(b.markers.palmL[1]>.3);
  assert.ok(length(sub(a.joints.pelvis.position,b.joints.pelvis.position))>.25);
});

test('Airflare has continuous joint positions at release, catch, replant and loop boundaries',()=>{
  for(const t of [0,.36,.96,1.2,1.76]){
    const a=evaluateMotion(rig,airflare,t-1e-7).result;
    const b=evaluateMotion(rig,airflare,t+1e-7).result;
    for(const j of rig.joints)assert.ok(length(sub(a.joints[j.id].position,b.joints[j.id].position))<.002,JSON.stringify({t,joint:j.id}));
  }
});

test('Airflare completes an unwrapped longitudinal turn without reversing the root yaw',()=>{
  const column=airflare.channels.findIndex(c=>c.kind==='rootRotation'&&c.axis[1]===1)+1;
  assert.ok(column>0);
  assert.ok(Math.abs(airflare.matrix.at(-1)![column]-airflare.matrix[0][column]-360)<1e-6);
  for(let i=1;i<airflare.matrix.length;i++){
    assert.ok(airflare.matrix[i][column]>=airflare.matrix[i-1][column],JSON.stringify({row:i}));
  }
});
