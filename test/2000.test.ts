import test from 'node:test';
import assert from 'node:assert/strict';
import {
  axisAngle,
  evaluateMotion,
  humanoidRig,
  length,
  rotate,
  scale,
  sub,
  Y,
  Z,
  ZERO,
} from '../src/index.ts';
import { twoThousand } from '../src/features/moves/2000.ts';
import type { Vec3 } from '../src/index.ts';

const near = (a: Vec3, b: Vec3, tolerance = 1e-8) =>
  assert.ok(length(sub(a, b)) < tolerance, JSON.stringify({ a, b }));

test('2000 keeps both stacked palms on the common spin axis with the compact reference support and centered body', () => {
  const initial = evaluateMotion(humanoidRig, twoThousand, 0).result;
  for (let i = 0; i <= 64; i++) {
    const t = (twoThousand.duration * i) / 64;
    const frame = evaluateMotion(humanoidRig, twoThousand, t);
    const pose = frame.result;
    assert.deepEqual(
      frame.sample.contacts.map((c) => c.marker),
      ['palmR', 'palmL'],
    );
    assert.ok(frame.ik?.converged);
    near(pose.markers.palmR, ZERO);
    near(pose.markers.palmL, [0, 0.05, 0]);
    for (const side of ['L', 'R']) {
      near(rotate(pose.joints['hand' + side].rotation, Z), [0, -1, 0]);
      assert.ok(
        pose.pose.joints['elbow' + side].flexion > 15 &&
          pose.pose.joints['elbow' + side].flexion < 40,
      );
      assert.ok(pose.markers['fingertips' + side][1] > 0.02);
      assert.ok(pose.joints['ankle' + side].position[1] > pose.joints.pelvis.position[1] + 0.15);
    }
    assert.ok(pose.markers.crown[1] > 0.25);
    assert.ok(pose.joints.pelvis.position[1] > 0.95);
    assert.ok(Math.hypot(pose.joints.pelvis.position[0], pose.joints.pelvis.position[2]) < 0.08);
    assert.ok(Math.hypot(pose.joints.head.position[0], pose.joints.head.position[2]) < 0.16);
    assert.ok(rotate(pose.pose.root.rotation, Y)[1] < -Math.cos((10 * Math.PI) / 180));
    assert.equal(pose.adjustments.length, 0);
    const yaw = axisAngle(Y, (360 * i) / 64);
    for (const id of [
      'pelvis',
      'thorax',
      'head',
      'shoulderR',
      'elbowR',
      'wristR',
      'shoulderL',
      'elbowL',
      'wristL',
    ]) {
      near(pose.joints[id].position, rotate(yaw, initial.joints[id].position));
    }
    for (const j of humanoidRig.joints) {
      assert.ok(pose.joints[j.id].position[1] >= -1e-8);
      if (j.parent !== null)
        assert.ok(
          Math.abs(
            length(sub(pose.joints[j.id].position, pose.joints[j.parent].position)) -
              length(j.offset),
          ) < 1e-8,
        );
    }
  }
});

test('2000 matches the gathered-leg coasting turn and joins the repeat without a velocity jump', () => {
  assert.equal(twoThousand.duration, 0.55);
  assert.equal(twoThousand.matrix.at(-1)![1] - twoThousand.matrix[0][1], 360);
  const frames = Array.from(
    { length: 97 },
    (_, i) => evaluateMotion(humanoidRig, twoThousand, (twoThousand.duration * i) / 96).result,
  );
  for (const pose of frames) {
    const separation = length(sub(pose.joints.ankleL.position, pose.joints.ankleR.position));
    assert.ok(separation > 0.065 && separation < 0.16, JSON.stringify({ separation }));
    assert.ok(pose.pose.joints.kneeL.flexion < 28 && pose.pose.joints.kneeR.flexion < 28);
  }
  for (const side of ['L', 'R']) {
    const bends = frames.map((p) => p.pose.joints['knee' + side].flexion);
    assert.ok(Math.max(...bends) - Math.min(...bends) > 12);
  }
  const h = 0.0005,
    at = frames[0],
    before = evaluateMotion(humanoidRig, twoThousand, -h).result,
    after = evaluateMotion(humanoidRig, twoThousand, h).result;
  for (const joint of humanoidRig.joints) {
    const id = joint.id;
    near(at.joints[id].position, before.joints[id].position, 0.015);
    const incoming = scale(sub(at.joints[id].position, before.joints[id].position), 1 / h);
    const outgoing = scale(sub(after.joints[id].position, at.joints[id].position), 1 / h);
    assert.ok(length(sub(incoming, outgoing)) < 0.15, JSON.stringify({ id, incoming, outgoing }));
  }
});
