import test from 'node:test';
import assert from 'node:assert/strict';
import {
  airflare,
  windmill,
  headspinPencil,
  headspinBall,
  backspinOpen,
  backspinPack,
  twoThousand,
  axisAngle,
  evaluateMotion,
  flare,
  headspin,
  humanoidRig,
  length,
  nineteenNinety,
  referenceMoves,
  rotate,
  sub,
  Y,
  Z,
  ZERO,
} from '../src/index.ts';
import type { Vec3 } from '../src/index.ts';
const near = (a: Vec3, b: Vec3, tolerance = 1e-8) =>
  assert.ok(length(sub(a, b)) < tolerance, JSON.stringify({ a, b }));

test('the reference catalogue exposes distinct immutable clips on the same rig', () => {
  assert.deepEqual(
    referenceMoves.map((move) => move.id),
    [
      'headspin',
      '1990',
      'flare',
      'airflare',
      '2000',
      'backspin-open',
      'backspin-pack',
      'headspin-ball',
      'headspin-pencil',
      'windmill',
    ],
  );
  assert.equal(referenceMoves[0], headspin);
  assert.equal(referenceMoves[1], nineteenNinety);
  assert.equal(referenceMoves[2], flare);
  assert.equal(referenceMoves[3], airflare);
  assert.equal(referenceMoves[4], twoThousand);
  assert.equal(referenceMoves[5], backspinOpen);
  assert.equal(referenceMoves[6], backspinPack);
  assert.equal(referenceMoves[7], headspinBall);
  assert.equal(referenceMoves[8], headspinPencil);
  assert.equal(referenceMoves[9], windmill);
  assert.ok(Object.isFrozen(referenceMoves));
  assert.ok(referenceMoves.every((move) => move.rigId === humanoidRig.id));
});

test('1990 spins on one flat palm for the full loop while the head and other hand remain clear', () => {
  const initial = evaluateMotion(humanoidRig, nineteenNinety, 0).result;
  for (let i = 0; i <= 48; i++) {
    const time = (nineteenNinety.duration * i) / 48;
    const frame = evaluateMotion(humanoidRig, nineteenNinety, time);
    const pose = frame.result;
    assert.equal(frame.sample.contacts.length, 1);
    assert.equal(frame.sample.contacts[0].marker, 'palmR');
    assert.ok(frame.ik?.converged);
    near(pose.markers.palmR, ZERO);
    near(rotate(pose.joints.handR.rotation, Z), [0, -1, 0]);
    assert.equal(pose.pose.joints.elbowR.flexion, 0);
    assert.equal(pose.adjustments.length, 0);
    assert.ok(pose.markers.crown[1] > 0.3);
    assert.ok(pose.markers.palmL[1] > 0.3);
    // The source's stable spin gathers the free arm and legs around the vertical axis.
    assert.ok(length(sub(pose.markers.palmL, pose.joints.thorax.position)) < 0.32);
    assert.ok(length(sub(pose.joints.ankleL.position, pose.joints.ankleR.position)) < 0.25);
    const trunk = sub(pose.joints.pelvis.position, pose.joints.head.position);
    assert.ok(trunk[1] / length(trunk) > Math.cos((12 * Math.PI) / 180));
    assert.ok(pose.markers.fingertipsR[1] >= -1e-8);
    assert.ok(pose.joints.ankleL.position[1] > pose.joints.pelvis.position[1] + 0.4);
    assert.ok(pose.joints.ankleR.position[1] > pose.joints.pelvis.position[1] + 0.4);
    const yaw = axisAngle(Y, (360 * i) / 48);
    for (const id of ['pelvis', 'shoulderR', 'elbowR', 'wristR', 'handR', 'head']) {
      near(pose.joints[id].position, rotate(yaw, initial.joints[id].position));
    }
    for (const joint of humanoidRig.joints) {
      assert.ok(pose.joints[joint.id].position[1] >= -1e-8);
      if (joint.parent !== null) {
        assert.ok(
          Math.abs(
            length(sub(pose.joints[joint.id].position, pose.joints[joint.parent].position)) -
              length(joint.offset),
          ) < 1e-8,
        );
      }
    }
  }
});

test('1990 animates its legs independently of the planted arm and loops continuously', () => {
  const a = evaluateMotion(humanoidRig, nineteenNinety, 0).result;
  const b = evaluateMotion(humanoidRig, nineteenNinety, nineteenNinety.duration / 2).result;
  assert.notEqual(a.pose.joints.hipL.abduction, b.pose.joints.hipL.abduction);
  assert.notEqual(a.pose.joints.kneeR.flexion, b.pose.joints.kneeR.flexion);
  assert.deepEqual(a.pose.joints.shoulderR, b.pose.joints.shoulderR);
  assert.ok(
    length(sub(b.joints.ankleR.position, rotate(axisAngle(Y, 180), a.joints.ankleR.position))) >
      0.01,
  );
  const before = evaluateMotion(humanoidRig, nineteenNinety, nineteenNinety.duration - 1e-8).result;
  for (const joint of humanoidRig.joints)
    near(a.joints[joint.id].position, before.joints[joint.id].position, 1e-6);
  assert.equal(nineteenNinety.duration, 1 / 3);
  const wrapped = evaluateMotion(humanoidRig, nineteenNinety, -nineteenNinety.duration / 4).result;
  near(
    wrapped.joints.ankleR.position,
    evaluateMotion(humanoidRig, nineteenNinety, (nineteenNinety.duration * 3) / 4).result.joints
      .ankleR.position,
  );
});
