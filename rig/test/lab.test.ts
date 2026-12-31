import test from 'node:test';
import assert from 'node:assert/strict';
import { defineMotion, headspin, humanoidRig, length, sub, ZERO } from '../src/index.ts';
import { addTrack, authoredAngle, definitionOf, deleteKeyframe, insertKeyframe, previewAt, removeTrack, sampledRow, setJointKeyframe, setMatrixCell } from '../lab/model.ts';

test('new keyframe samples unwrapped values without altering the reference',()=>{
  const clip=insertKeyframe(headspin,.3);
  assert.deepEqual(clip.matrix,[[0,0],[.3,90],[1.2,360]]);
  assert.equal(insertKeyframe(clip,.3),clip);
  assert.deepEqual(headspin.matrix,[[0,0],[1.2,360]]);
  assert.deepEqual(sampledRow(clip,1.2),[1.2,360]);
  assert.throws(()=>insertKeyframe(clip,1.3),/ausserhalb/);
});
test('joint edits create a track at the playhead, preserve base values and produce real rig poses',()=>{
  const clip=setJointKeyframe(headspin,.3,'kneeL','flexion',70);
  assert.deepEqual(clip.matrix,[[0,0,100],[.3,90,70],[1.2,360,100]]);
  assert.equal(authoredAngle(clip,.3,'kneeL','flexion'),70);
  assert.equal(previewAt(clip,.3).result.pose.joints.kneeL.flexion,70);
  assert.ok(length(sub(previewAt(clip,.3).result.markers.crown,ZERO))<1e-9);
  const next=setJointKeyframe(clip,.3,'kneeL','flexion',80);
  assert.equal(next.channels.length,2);
  assert.equal(next.matrix[1][2],80);
  assert.equal(headspin.channels.length,1);
});
test('matrix edits, row deletion, added and removed tracks retain valid immutable dimensions',()=>{
  let clip=insertKeyframe(headspin,.6);
  clip=setMatrixCell(clip,1,1,120);
  assert.equal(clip.matrix[1][1],120);
  assert.throws(()=>setMatrixCell(clip,1,0,1.3),/increase/);
  clip=addTrack(clip,{kind:'rootPosition',axis:0},.3);
  assert.deepEqual(clip.matrix[1],[.6,120,.3]);
  clip=removeTrack(clip,0);
  assert.deepEqual(clip.matrix[1],[.6,.3]);
  clip=deleteKeyframe(clip,1);
  assert.deepEqual(clip.matrix,[[0,.3],[1.2,.3]]);
  assert.throws(()=>deleteKeyframe(clip,0),/Start und Ende/);
  const longer=setMatrixCell(clip,1,0,2.4);
  assert.equal(longer.contacts?.[0].to,2.4);
  assert.ok(previewAt(longer,2).ik?.converged);
});
test('step interpolation and loop terminal frame remain independently editable',()=>{
  const definition={...definitionOf(headspin),channels:[{kind:'joint',joint:'kneeL',channel:'flexion',interpolation:'step'}] as const,matrix:[[0,20],[.6,40],[1.2,80]]};
  const clip=defineMotion(humanoidRig,definition);
  assert.deepEqual(sampledRow(clip,.3),[.3,20]);
  assert.equal(authoredAngle(clip,1.2,'kneeL','flexion'),80);
  const endpoint=previewAt(clip,1.2);
  assert.equal(endpoint.result.pose.joints.kneeL.flexion,80);
  assert.ok(endpoint.ik?.converged);
  const json=JSON.parse(JSON.stringify(definitionOf(clip)));
  assert.deepEqual(defineMotion(humanoidRig,json),clip);
});
