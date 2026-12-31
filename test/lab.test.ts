import test from 'node:test';
import assert from 'node:assert/strict';
import { defineMotion, headspinBall, flare, humanoidRig, length, sub, ZERO } from '../src/index.ts';
import {
  addTrack,
  authoredAngle,
  definitionOf,
  deleteKeyframe,
  insertKeyframe,
  motionFraming,
  previewAt,
  removeTrack,
  sampledRow,
  setJointKeyframe,
  setMatrixCell,
} from '../lab/model.ts';

// The editor tests use a two-row single-track spin fixture, independent of
// the default reference move's now multi-joint choreography.
const fixture = headspinBall;
const duration = fixture.duration,
  quarter = duration / 4,
  half = duration / 2;

test('new keyframe samples unwrapped values without altering the reference', () => {
  const clip = insertKeyframe(fixture, quarter);
  assert.deepEqual(clip.matrix, [
    [0, 0],
    [quarter, 90],
    [duration, 360],
  ]);
  assert.equal(insertKeyframe(clip, quarter), clip);
  assert.deepEqual(fixture.matrix, [
    [0, 0],
    [duration, 360],
  ]);
  assert.deepEqual(sampledRow(clip, duration), [duration, 360]);
  assert.throws(() => insertKeyframe(clip, duration + 0.1), /ausserhalb/);
});
test('joint edits create a track at the playhead, preserve base values and produce real rig poses', () => {
  const clip = setJointKeyframe(fixture, quarter, 'kneeL', 'flexion', 90);
  assert.deepEqual(clip.matrix, [
    [0, 0, 112],
    [quarter, 90, 90],
    [duration, 360, 112],
  ]);
  assert.equal(authoredAngle(clip, quarter, 'kneeL', 'flexion'), 90);
  assert.equal(previewAt(clip, quarter).result.pose.joints.kneeL.flexion, 90);
  assert.ok(length(sub(previewAt(clip, quarter).result.markers.crown, ZERO)) < 1e-9);
  const next = setJointKeyframe(clip, quarter, 'kneeL', 'flexion', 80);
  assert.equal(next.channels.length, 2);
  assert.equal(next.matrix[1][2], 80);
  assert.equal(fixture.channels.length, 1);
});
test('matrix edits, row deletion, added and removed tracks retain valid immutable dimensions', () => {
  let clip = insertKeyframe(fixture, half);
  clip = setMatrixCell(clip, 1, 1, 120);
  assert.equal(clip.matrix[1][1], 120);
  assert.throws(() => setMatrixCell(clip, 1, 0, 1.3), /increase/);
  clip = addTrack(clip, { kind: 'rootPosition', axis: 0 }, 0.3);
  assert.deepEqual(clip.matrix[1], [half, 120, 0.3]);
  clip = removeTrack(clip, 0);
  assert.deepEqual(clip.matrix[1], [half, 0.3]);
  clip = deleteKeyframe(clip, 1);
  assert.deepEqual(clip.matrix, [
    [0, 0.3],
    [duration, 0.3],
  ]);
  assert.throws(() => deleteKeyframe(clip, 0), /Start und Ende/);
  const longer = setMatrixCell(clip, 1, 0, 2.4);
  assert.equal(longer.contacts?.[0].to, 2.4);
  assert.ok(previewAt(longer, 2).ik?.converged);
});
test('step interpolation and loop terminal frame remain independently editable', () => {
  const definition = {
    ...definitionOf(fixture),
    channels: [
      { kind: 'joint', joint: 'kneeL', channel: 'flexion', interpolation: 'step' },
    ] as const,
    matrix: [
      [0, 20],
      [half, 40],
      [duration, 80],
    ],
  };
  const clip = defineMotion(humanoidRig, definition);
  assert.deepEqual(sampledRow(clip, quarter), [quarter, 20]);
  assert.equal(authoredAngle(clip, duration, 'kneeL', 'flexion'), 80);
  const endpoint = previewAt(clip, duration);
  assert.equal(endpoint.result.pose.joints.kneeL.flexion, 80);
  assert.ok(endpoint.ik?.converged);
  const json = JSON.parse(JSON.stringify(definitionOf(clip)));
  assert.deepEqual(defineMotion(humanoidRig, json), clip);
});

test('motion uses one cached framing covering the clip rather than zooming every pose', () => {
  const frame = motionFraming(flare);
  assert.equal(motionFraming(flare), frame);
  for (let i = 0; i <= 24; i++) {
    const pose = previewAt(flare, (flare.duration * i) / 24).result;
    for (const j of Object.values(pose.joints)) {
      const [x, y, z] = j.position;
      assert.ok(y - 0.13 >= frame.minY && y + 0.13 <= frame.maxY);
      assert.ok(Math.hypot(x, z) + 0.14 <= frame.radius);
    }
  }
});
