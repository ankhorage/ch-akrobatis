import test from 'node:test';
import assert from 'node:assert/strict';
import {
  defineMotion,
  sampleMotion,
  evaluateMotion,
  headspin,
  headspinBall,
  headspinPencil,
  humanoidRig,
  axisAngle,
  multiply,
  rotate,
  Y,
  Z,
  X,
  ZERO,
  length,
  sub,
  add,
  scale,
  dot,
} from '../src/index.ts';
import type { MotionDefinition, Vec3 } from '../src/index.ts';
const rig = humanoidRig;
const near = (a: Vec3, b: Vec3, tolerance = 1e-8) =>
  assert.ok(length(sub(a, b)) < tolerance, JSON.stringify({ a, b }));
const clipData: MotionDefinition = {
  id: 'test-clip',
  loop: false,
  basePose: { root: { rotation: axisAngle(X, 30) }, joints: { hipL: { flexion: 20 } } },
  channels: [
    { kind: 'joint', joint: 'kneeL', channel: 'flexion' },
    { kind: 'rootPosition', axis: 0 },
    { kind: 'rootRotation', axis: Y, space: 'world' },
    { kind: 'rootRotation', axis: Z, space: 'local' },
    { kind: 'joint', joint: 'kneeR', channel: 'flexion', interpolation: 'step' },
  ],
  matrix: [
    [0, 0, 1, 0, 0, 0],
    [1, 100, 2, 180, 90, 80],
    [2, 200, 3, 360, 180, 120],
  ],
};
test('motion matrix interpolates named coordinates and ordered unwrapped rotations', () => {
  const clip = defineMotion(rig, clipData);
  const sample = sampleMotion(clip, 0.5);
  assert.equal(sample.pose.joints?.kneeL.flexion, 50);
  assert.equal(sample.pose.joints?.hipL.flexion, 20);
  assert.equal(sample.pose.joints?.kneeR.flexion, 0);
  assert.equal(sampleMotion(clip, 1).pose.joints?.kneeR.flexion, 80);
  near(sample.pose.root!.position!, [1.5, 0, 0]);
  const expected = multiply(multiply(axisAngle(Y, 90), axisAngle(X, 30)), axisAngle(Z, 45));
  near(rotate(sample.pose.root!.rotation!, X), rotate(expected, X));
  assert.equal(sampleMotion(clip, -1).time, 0);
  assert.equal(sampleMotion(clip, 10).time, 2);
  const end = evaluateMotion(rig, clip, 2).result;
  assert.equal(end.pose.joints.kneeL.flexion, 150);
  assert.equal(end.pose.joints.kneeR.flexion, 120);
  assert.ok(end.adjustments.some((a) => a.joint === 'kneeL'));
  assert.ok(Object.isFrozen(clip.matrix[0]));
});
test('contacts use generic time windows including the last non-loop frame and expose residuals', () => {
  const clip = defineMotion(rig, {
    id: 'contact',
    loop: false,
    channels: [],
    matrix: [[0], [2]],
    contacts: [
      { marker: 'palmL', target: ZERO, from: 0.5, to: 1 },
      { marker: 'crown', target: ZERO, from: 1, to: 2 },
    ],
    contactIK: { joints: [], allowRootTranslation: true },
  });
  assert.equal(evaluateMotion(rig, clip, 0.25).ik, undefined);
  near(evaluateMotion(rig, clip, 0.5).result.markers.palmL, ZERO);
  near(evaluateMotion(rig, clip, 1).result.markers.crown, ZERO);
  near(evaluateMotion(rig, clip, 2).result.markers.crown, ZERO);
  const impossible = defineMotion(rig, { ...clip, contactIK: { joints: [] } });
  assert.equal(evaluateMotion(rig, impossible, 1).ik?.converged, false);
  const authored = defineMotion(rig, {
    ...clip,
    basePose: { joints: { kneeL: { flexion: 200 } } },
  });
  const frame = evaluateMotion(rig, authored, 1);
  assert.equal(frame.result.pose.joints.kneeL.flexion, 150);
  assert.ok(frame.result.adjustments.some((a) => a.joint === 'kneeL' && a.requested === 200));
});
test('motion rejects invalid rows, references, channels and overlapping contacts', () => {
  const make = (changes: Partial<MotionDefinition>) =>
    defineMotion(rig, { ...clipData, ...changes });
  assert.throws(() => make({ matrix: [[0], [1]] }), /width/);
  assert.throws(
    () =>
      make({
        matrix: [
          [0, 0, 0, 0, 0, 0],
          [0, 0, 0, 0, 0, 0],
        ],
      }),
    /increase/,
  );
  assert.throws(
    () =>
      make({
        matrix: [
          [0, 0, 0, 0, 0, 0],
          [1, NaN, 0, 0, 0, 0],
        ],
      }),
    /finite/,
  );
  assert.throws(
    () => make({ channels: [{ kind: 'joint', joint: 'missing', channel: 'flexion' }] }),
    /unknown motion channel/,
  );
  assert.throws(
    () => make({ channels: [clipData.channels[0], clipData.channels[0]] }),
    /duplicate/,
  );
  assert.throws(
    () => make({ contacts: [{ marker: 'missing', target: ZERO, from: 0, to: 1 }] }),
    /unknown motion contact/,
  );
  assert.throws(
    () => make({ contacts: [{ marker: 'crown', target: ZERO, from: 0, to: 3 }] }),
    /interval/,
  );
  assert.throws(
    () =>
      make({
        contacts: [
          { marker: 'crown', target: ZERO, from: 0, to: 1 },
          { marker: 'crown', target: ZERO, from: 0.5, to: 2 },
        ],
      }),
    /overlapping/,
  );
  assert.throws(() => sampleMotion(make({}), Infinity), /finite/);
});
test('Headspin performs a full reference turn with invariant bone lengths and planted vertical crown', () => {
  const first = evaluateMotion(rig, headspin, 0).result;
  assert.equal(headspin.duration, 0.625);
  assert.equal(headspin.matrix[0][1], 0);
  assert.equal(headspin.matrix.at(-1)![1], -360);
  for (const [time, yaw] of headspin.matrix) {
    const p = evaluateMotion(rig, headspin, time).result;
    near(rotate(p.pose.root.rotation, Z), rotate(axisAngle(Y, yaw), Z));
  }
  for (let i = 0; i <= 96; i++) {
    const t = (headspin.duration * i) / 96;
    const frame = evaluateMotion(rig, headspin, t);
    assert.ok(frame.ik?.converged);
    near(frame.result.markers.crown, ZERO);
    near(frame.result.markers.headCenter, [0, 0.125, 0]);
    assert.equal(frame.result.adjustments.length, 0);
    for (const j of rig.joints) {
      const position = frame.result.joints[j.id].position;
      if (j.parent)
        assert.ok(
          Math.abs(
            length(sub(position, frame.result.joints[j.parent].position)) - length(j.offset),
          ) < 1e-8,
        );
      assert.ok(position[1] >= -1e-8);
    }
    assert.ok(Object.values(frame.result.markers).every((p) => p[1] >= -1e-8));
  }
  const h = 1e-7,
    before = evaluateMotion(rig, headspin, -h).result,
    after = evaluateMotion(rig, headspin, h).result;
  for (const j of rig.joints) {
    const a = first.joints[j.id].position,
      b = before.joints[j.id].position,
      c = after.joints[j.id].position;
    near(a, b, 1e-5);
    near(scale(sub(a, b), 1 / h), scale(sub(c, a), 1 / h), 0.001);
  }
  near(
    evaluateMotion(rig, headspin, -headspin.duration * 0.25).result.markers.palmR,
    evaluateMotion(rig, headspin, headspin.duration * 0.75).result.markers.palmR,
  );
  near(
    evaluateMotion(rig, headspin, headspin.duration * 3).result.markers.palmR,
    first.markers.palmR,
  );
});

test('Headspin matches the coasting reference: open bent knees, lateral arms and asymmetric balance corrections', () => {
  const samples = Array.from(
    { length: 33 },
    (_, i) => evaluateMotion(rig, headspin, (headspin.duration * i) / 32).result,
  );
  for (const p of samples) {
    assert.ok(Math.hypot(p.joints.pelvis.position[0], p.joints.pelvis.position[2]) < 0.1);
    assert.ok(p.joints.pelvis.position[1] > 0.7);
    assert.ok(length(sub(p.joints.kneeL.position, p.joints.kneeR.position)) > 0.7);
    assert.ok(length(sub(p.joints.handL.position, p.joints.handR.position)) > 1.4);
    for (const side of ['L', 'R']) {
      assert.ok(p.pose.joints['knee' + side].flexion > 70);
      assert.ok(
        p.pose.joints['elbow' + side].flexion > 15 && p.pose.joints['elbow' + side].flexion < 50,
      );
      assert.ok(p.joints['ankle' + side].position[1] > p.joints['knee' + side].position[1] + 0.3);
      // The selected coasting turn is unassisted; hands stay above the floor.
      assert.ok(p.markers['palm' + side][1] > 0.1);
      assert.ok(p.markers['fingertips' + side][1] > 0);
    }
  }
  const spread = (values: number[]) => Math.max(...values) - Math.min(...values);
  for (const side of ['L', 'R']) {
    assert.ok(spread(samples.map((p) => p.pose.joints['knee' + side].flexion)) > 14);
    assert.ok(spread(samples.map((p) => p.pose.joints['elbow' + side].flexion)) > 12);
  }
  const first = samples[0],
    back = samples[16];
  assert.ok(first.pose.joints.kneeR.flexion > first.pose.joints.kneeL.flexion);
  assert.ok(back.pose.joints.kneeL.flexion > back.pose.joints.kneeR.flexion);
});

test('Headspin Ball keeps its compact shin-held pose and crown pivot through the faster loop', () => {
  const first = evaluateMotion(rig, headspinBall, 0).result;
  assert.ok(headspinBall.duration < headspin.duration);
  for (let i = 0; i <= 32; i++) {
    const t = (headspinBall.duration * i) / 32,
      frame = evaluateMotion(rig, headspinBall, t),
      p = frame.result;
    assert.ok(frame.ik?.converged);
    near(p.markers.crown, ZERO);
    near(p.markers.headCenter, [0, 0.125, 0]);
    assert.equal(p.adjustments.length, 0);
    for (const side of ['L', 'R']) {
      assert.ok(p.pose.joints['hip' + side].flexion > 110);
      assert.ok(p.pose.joints['knee' + side].flexion > 100);
      const knee = p.joints['knee' + side].position,
        ankle = p.joints['ankle' + side].position;
      const shin = add(knee, scale(sub(ankle, knee), 0.42));
      const v = sub(p.markers['palm' + side], shin);
      assert.ok(Math.abs(length(v) - 0.055) < 0.001);
      assert.ok(dot(rotate(p.joints['hand' + side].rotation, Z), scale(v, -1)) > 0.045);
    }
    const yaw = axisAngle(Y, (360 * i) / 32);
    for (const j of rig.joints)
      near(p.joints[j.id].position, rotate(yaw, first.joints[j.id].position));
    assert.ok(Object.values(p.markers).every((v) => v[1] >= -1e-8));
  }
});

test('Pencil Headspin keeps straight legs together and arms extended sideways through the loop', () => {
  const first = evaluateMotion(rig, headspinPencil, 0).result;
  for (let i = 0; i <= 32; i++) {
    const p = evaluateMotion(rig, headspinPencil, (headspinPencil.duration * i) / 32).result;
    near(p.markers.crown, ZERO);
    near(p.markers.headCenter, [0, 0.125, 0]);
    assert.equal(p.adjustments.length, 0);
    assert.ok(length(sub(p.joints.ankleL.position, p.joints.ankleR.position)) < 0.1);
    assert.ok(length(sub(p.joints.handL.position, p.joints.handR.position)) > 1.35);
    for (const side of ['L', 'R']) {
      assert.equal(p.pose.joints['knee' + side].flexion, 0);
      assert.ok(p.joints['ankle' + side].position[1] > p.joints.pelvis.position[1] + 0.85);
      assert.ok(
        Math.abs(p.joints['hand' + side].position[1] - p.joints['shoulder' + side].position[1]) <
          0.1,
      );
    }
    const yaw = axisAngle(Y, (360 * i) / 32);
    for (const j of rig.joints)
      near(p.joints[j.id].position, rotate(yaw, first.joints[j.id].position));
  }
});
