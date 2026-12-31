import test from 'node:test';
import assert from 'node:assert/strict';
import { axisAngle, constrainPose, dot, evaluateMotion, humanoidRig, length, rotate, sub, Y, Z, ZERO } from '../src/index.ts';
import { halos } from '../src/moves/halos.ts';

test('Halos keep the crown planted while alternating fixed palm pushes and free arm phases',()=>{
  const supportStates=new Set<string>();
  for(let i=0;i<=128;i++){
    const t=halos.duration*i/128;
    const frame=evaluateMotion(humanoidRig,halos,t);
    const p=frame.result;
    assert.ok(frame.ik?.converged,JSON.stringify({t,residuals:frame.ik?.residuals}));
    const support=frame.sample.contacts.map(c=>c.marker).sort().join(',');
    supportStates.add(support);
    assert.ok(frame.sample.contacts.some(c=>c.marker==='crown'));
    for(const contact of frame.sample.contacts){
      assert.ok(contact.marker);
      assert.ok(length(sub(p.markers[contact.marker],contact.target))<=.0003,JSON.stringify({t,marker:contact.marker}));
    }
    assert.ok(length(sub(p.markers.crown,ZERO))<.0003);
    assert.ok(p.joints.head.position[1]>.124);
    assert.ok(Math.hypot(p.joints.pelvis.position[0],p.joints.pelvis.position[2])>.14);
    assert.ok(constrainPose(humanoidRig,p.pose).adjustments.length===0);
    for(const j of humanoidRig.joints){
      assert.ok(p.joints[j.id].position[1]>=-.002,JSON.stringify({t,joint:j.id,p:p.joints[j.id].position}));
      if(j.parent!==null)assert.ok(Math.abs(length(sub(p.joints[j.id].position,p.joints[j.parent].position))-length(j.offset))<1e-8);
    }
    for(const [id,v] of Object.entries(p.markers))assert.ok(v[1]>=-.002,JSON.stringify({t,id,v}));
  }
  assert.deepEqual(supportStates,new Set(['crown,palmL','crown,palmR','crown,palmL,palmR','crown']));
  assert.ok(evaluateMotion(humanoidRig,halos,.68).result.markers.palmL[1]>.2);
  assert.ok(evaluateMotion(humanoidRig,halos,0).result.markers.palmR[1]>.3);
});

test('Halos use a tilted scissor sweep and complete a revolution distinct from a locked-pose headspin',()=>{
  const heights:number[]=[];
  for(let i=0;i<4;i++){
    const p=evaluateMotion(humanoidRig,halos,.32*i).result;
    const radial=[p.joints.pelvis.position[0],0,p.joints.pelvis.position[2]] as const;
    assert.ok(dot(radial,rotate(axisAngle(Y,90*i),[1,0,0]))>.14);
    assert.ok(p.joints.ankleR.position[1]>p.joints.ankleL.position[1]+.25);
    assert.ok(length(sub(p.joints.ankleL.position,p.joints.ankleR.position))>1);
    heights.push(p.joints.pelvis.position[1]);
  }
  assert.ok(Math.max(...heights)-Math.min(...heights)>.06);
});

test('Halos maintain continuous joint positions through the hand swaps and loop seam',()=>{
  for(const t of [0,.36,.40,.44,.60,.96,1.12]){
    const a=evaluateMotion(humanoidRig,halos,t-1e-6).result;
    const b=evaluateMotion(humanoidRig,halos,t+1e-6).result;
    for(const j of humanoidRig.joints)assert.ok(length(sub(a.joints[j.id].position,b.joints[j.id].position))<.002,JSON.stringify({t,joint:j.id}));
  }
});
