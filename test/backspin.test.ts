import test from 'node:test';
import assert from 'node:assert/strict';
import {
  add,
  axisAngle,
  dot,
  evaluateMotion,
  humanoidRig,
  length,
  rotate,
  scale,
  sub,
  Y,
  ZERO,
} from '../src/index.ts';
import { backspinOpen, backspinPack } from '../src/features/moves/backspin.ts';

const rig = humanoidRig;

test('both independent Backspin loops rotate on their upper back without floor penetration', () => {
  for (const clip of [backspinOpen, backspinPack]) {
    const start = evaluateMotion(rig, clip, 0).result;
    for (let i = 0; i <= 48; i++) {
      const time = (clip.duration * i) / 48;
      const frame = evaluateMotion(rig, clip, time);
      const p = frame.result;
      assert.equal(frame.sample.contacts.length, 1);
      assert.equal(frame.sample.contacts[0].marker, 'upperBack');
      assert.ok(frame.ik?.converged);
      assert.ok(length(sub(p.markers.upperBack, ZERO)) < 1e-8);
      assert.ok(p.joints.head.position[1] > 0.125);
      for (const j of rig.joints) {
        assert.ok(
          p.joints[j.id].position[1] >= -0.001,
          JSON.stringify({ id: clip.id, time, joint: j.id }),
        );
        if (j.parent !== null)
          assert.ok(
            Math.abs(
              length(sub(p.joints[j.id].position, p.joints[j.parent].position)) - length(j.offset),
            ) < 1e-8,
          );
      }
      for (const [marker, point] of Object.entries(p.markers)) {
        assert.ok(point[1] >= -0.001, JSON.stringify({ id: clip.id, time, marker, point }));
      }
      const expected = rotate(axisAngle(Y, (360 * i) / 48), start.joints.pelvis.position);
      assert.ok(length(sub(p.joints.pelvis.position, expected)) < 1e-8);
      assert.equal(p.adjustments.length, 0);
    }
    const end = evaluateMotion(rig, clip, clip.duration - 1e-8).result;
    for (const j of rig.joints)
      assert.ok(length(sub(start.joints[j.id].position, end.joints[j.id].position)) < 1e-6);
  }
  assert.notEqual(backspinOpen.id, backspinPack.id);
  assert.ok(backspinPack.duration < backspinOpen.duration);
});

test('open Backspin sweeps its separated feet and arms independently', () => {
  for (let i = 0; i < 32; i++) {
    const p = evaluateMotion(rig, backspinOpen, (backspinOpen.duration * i) / 32).result;
    assert.ok(length(sub(p.joints.ankleL.position, p.joints.ankleR.position)) > 0.9);
    assert.ok(length(sub(p.markers.palmL, p.markers.palmR)) > 1.2);
  }
  const a = evaluateMotion(rig, backspinOpen, 0).result.pose.joints;
  const b = evaluateMotion(rig, backspinOpen, 0.3).result.pose.joints;
  assert.notEqual(a.hipL.flexion, b.hipL.flexion);
  assert.notEqual(a.hipR.flexion, b.hipR.flexion);
  assert.notEqual(a.shoulderL.flexion, b.shoulderL.flexion);
});

test('Päckli holds both raised shins in a compact posture throughout its fast loop', () => {
  for (let i = 0; i < 32; i++) {
    const p = evaluateMotion(rig, backspinPack, (backspinPack.duration * i) / 32).result;
    assert.ok(length(sub(p.joints.ankleL.position, p.joints.ankleR.position)) < 0.4);
    assert.ok(length(sub(p.markers.palmL, p.markers.palmR)) < 0.5);
    for (const side of ['L', 'R']) {
      const knee = p.joints['knee' + side],
        ankle = p.joints['ankle' + side];
      const shinCenter = add(knee.position, scale(sub(ankle.position, knee.position), 0.35));
      const shinSurface = add(
        shinCenter,
        rotate(knee.rotation, [side === 'L' ? -0.065 : 0.065, 0, 0]),
      );
      const palm = p.markers['palm' + side];
      assert.ok(length(sub(palm, shinSurface)) < 0.01);
      const palmNormal = rotate(p.joints['hand' + side].rotation, [0, 0, 1]);
      assert.ok(dot(palmNormal, rotate(knee.rotation, [side === 'L' ? 1 : -1, 0, 0])) > 0.85);
      assert.ok(length(sub(knee.position, p.joints.thorax.position)) < 0.35);
      assert.ok(ankle.position[1] - knee.position[1] > 0.35);
      assert.ok(p.pose.joints['hip' + side].flexion > 115);
    }
  }
});
