import test from 'node:test';
import assert from 'node:assert/strict';
import {
  add,
  axisAngle,
  channels,
  constrainAngles,
  constrainPose,
  defineRig,
  evaluatePose,
  humanoidRig,
  length,
  multiply,
  placeMarker,
  rotate,
  sub,
  X,
  Y,
  Z,
  ZERO,
} from '../src/index.ts';
import type { JointDefinition, JointAngles, Pose, Vec3 } from '../src/index.ts';

const rig = humanoidRig;
const joint = (id: string) => rig.joints.find((j) => j.id === id)!;
function near(a: number, b: number, eps = 1e-8) {
  assert.ok(Math.abs(a - b) < eps, a + ' != ' + b);
}
function nearV(a: Vec3, b: Vec3) {
  near(length(sub(a, b)), 0);
}
const rotation = axisAngle(Z, 180);
const specimen: Pose = {
  joints: {
    clavicleL: { elevation: 20, protraction: 12 },
    shoulderL: { flexion: 80, abduction: 55, axialRotation: 30 },
    elbowL: { flexion: 80 },
    forearmL: { pronation: 60 },
    wristL: { flexion: -45, deviation: 9 },
    hipL: { flexion: 90, abduction: 45, axialRotation: 20 },
    kneeL: { flexion: 110 },
    ankleL: { dorsiflexion: -25, inversion: 10 },
    hipR: { flexion: 20, abduction: 35 },
    kneeR: { flexion: 20 },
    toeR: { extension: 20 },
    lumbar: { flexion: 15, sideBend: 10, axialRotation: 12 },
    thorax: { flexion: -9, sideBend: -12, axialRotation: 25 },
  },
};

test('canonical topology, immutable model and neutral bilateral proportions', () => {
  assert.equal(rig.root, 'pelvis');
  assert.equal(rig.joints.length, 25);
  assert.equal(rig.markers.length, 15);
  assert.ok(Object.isFrozen(rig.joints[0].offset));
  const p = evaluatePose(rig);
  for (const j of rig.joints.filter((j) => j.id.endsWith('L'))) {
    const left = p.joints[j.id].position,
      right = p.joints[j.id.slice(0, -1) + 'R'].position;
    nearV(left, [-right[0], right[1], right[2]]);
  }
  const grounded = placeMarker(rig, {}, 'heelL', ZERO);
  const g = evaluatePose(rig, grounded);
  near(g.markers.heelR[1], 0);
  near(g.markers.ballOfFootL[1], 0);
  near(g.markers.ballOfFootR[1], 0);
});
test('elbows and knees are one-axis hinges and cannot extend backwards', () => {
  for (const id of ['elbowL', 'elbowR', 'kneeL', 'kneeR']) {
    const c = joint(id).constraint;
    assert.equal(c.kind, 'hinge');
    assert.deepEqual(constrainAngles(c, { flexion: -45 }), { flexion: 0 });
    assert.deepEqual(constrainAngles(c, { flexion: 200 }), { flexion: 150 });
    assert.throws(() => constrainAngles(c, { abduction: 20 }), /unknown joint channel/);
  }
  const p = evaluatePose(rig, { joints: { elbowL: { flexion: 90 }, kneeR: { flexion: 90 } } });
  assert.ok(p.joints.wristL.position[2] > p.joints.elbowL.position[2]);
  assert.ok(p.joints.ankleR.position[2] < p.joints.kneeR.position[2]);
});
test('asymmetric coupled swing forbids combined extremes and is idempotent', () => {
  const c = joint('hipR').constraint;
  assert.equal(c.kind, 'ball');
  const a = constrainAngles(c, { flexion: 125, abduction: 60, axialRotation: 100 });
  near(Math.hypot(a.flexion / 125, a.abduction / 60), 1);
  assert.equal(a.axialRotation, 45);
  const b = constrainAngles(c, { flexion: -30, abduction: -30 });
  near(Math.hypot(b.flexion / 30, b.abduction / 30), 1);
  const again = constrainAngles(c, a);
  for (const key of Object.keys(a)) near(again[key], a[key]);
});
test('shoulder axial rotation does not redirect the upper arm; elbow bend plane rotates', () => {
  const base = { flexion: 72, abduction: 25, axialRotation: 0 };
  const a = evaluatePose(rig, { joints: { shoulderR: base, elbowR: { flexion: 90 } } });
  const b = evaluatePose(rig, {
    joints: { shoulderR: { ...base, axialRotation: 80 }, elbowR: { flexion: 90 } },
  });
  nearV(a.joints.shoulderR.position, b.joints.shoulderR.position);
  nearV(a.joints.elbowR.position, b.joints.elbowR.position);
  assert.ok(length(sub(a.joints.wristR.position, b.joints.wristR.position)) > 0.1);
});
test('forearm pronation is independent from elbow flexion and rotates the palm', () => {
  const p = (pronation: number) =>
    evaluatePose(rig, { joints: { elbowL: { flexion: 90 }, forearmL: { pronation } } });
  const a = p(0),
    b = p(80);
  nearV(a.joints.elbowL.position, b.joints.elbowL.position);
  nearV(a.joints.wristL.position, b.joints.wristL.position);
  assert.ok(length(sub(a.markers.palmL, b.markers.palmL)) > 0.02);
});
test('the shoulder girdle carries the arm and ankle/toe contacts follow the foot', () => {
  const a = evaluatePose(rig),
    b = evaluatePose(rig, {
      joints: {
        clavicleR: { elevation: 25 },
        ankleL: { dorsiflexion: 20 },
        toeL: { extension: 30 },
      },
    });
  assert.ok(b.joints.shoulderR.position[1] > a.joints.shoulderR.position[1]);
  nearV(a.joints.ankleL.position, b.joints.ankleL.position);
  assert.ok(length(sub(a.markers.heelL, b.markers.heelL)) > 0.01);
  assert.ok(length(sub(a.markers.toeTipL, b.markers.toeTipL)) > 0.01);
});
test('identical semantic left/right channels produce mirrored limbs', () => {
  const joints: Record<string, JointAngles> = {};
  for (const name of [
    'clavicle',
    'shoulder',
    'elbow',
    'forearm',
    'wrist',
    'hip',
    'knee',
    'ankle',
    'toe',
  ]) {
    const l = joint(name + 'L');
    const a = Object.fromEntries(channels(l.constraint).map((c) => [c.name, c.max * 0.4]));
    joints[name + 'L'] = a;
    joints[name + 'R'] = a;
  }
  const p = evaluatePose(rig, { joints });
  for (const j of rig.joints.filter((j) => j.id.endsWith('L'))) {
    const l = p.joints[j.id].position,
      r = p.joints[j.id.slice(0, -1) + 'R'].position;
    nearV(l, [-r[0], r[1], r[2]]);
  }
});
test('forward kinematics preserves all offsets under constrained articulation and inversion', () => {
  const p = evaluatePose(rig, { ...specimen, root: { rotation, position: [1, 2, 3] } });
  for (const j of rig.joints)
    if (j.parent !== null) {
      near(length(sub(p.joints[j.id].position, p.joints[j.parent].position)), length(j.offset));
      near(Math.hypot(...p.joints[j.id].rotation), 1);
    }
  assert.ok(p.adjustments.length > 0);
  const q = evaluatePose(rig, p.pose);
  assert.equal(q.adjustments.length, 0);
  for (const j of rig.joints) nearV(p.joints[j.id].position, q.joints[j.id].position);
});
test('world root transform carries all joints and contact markers rigidly', () => {
  const a = evaluatePose(rig, specimen);
  const q = multiply(axisAngle(X, 43), axisAngle(Y, 79)),
    t: Vec3 = [0.5, 2, -0.7];
  const b = evaluatePose(rig, { ...specimen, root: { rotation: q, position: t } });
  for (const j of rig.joints)
    nearV(b.joints[j.id].position, add(t, rotate(q, a.joints[j.id].position)));
  for (const m of rig.markers) nearV(b.markers[m.id], add(t, rotate(q, a.markers[m.id])));
});
test('inverted crown contact stays planted for a full turn; placement is reusable for hands and feet', () => {
  for (let yaw = 0; yaw <= 360; yaw += 30) {
    const root = { rotation: multiply(axisAngle(Y, yaw), rotation) };
    const p = placeMarker(rig, { ...specimen, root }, 'crown', ZERO);
    nearV(evaluatePose(rig, p).markers.crown, ZERO);
  }
  const target: Vec3 = [1, 2, 3];
  for (const marker of ['palmL', 'heelR', 'toeTipR']) {
    nearV(evaluatePose(rig, placeMarker(rig, specimen, marker, target)).markers[marker], target);
  }
});
test('invalid poses are rejected; bounded values report per-channel adjustments without mutating input', () => {
  assert.throws(() => constrainPose(rig, { joints: { unknown: {} } }), /unknown joint/);
  assert.throws(() => constrainPose(rig, { joints: { kneeL: { flexion: Infinity } } }), /finite/);
  assert.throws(() => constrainPose(rig, { root: { rotation: [0, 0, 0, 0] } }), /nonzero/);
  assert.throws(() => placeMarker(rig, {}, 'missing', ZERO), /unknown marker/);
  const p = { joints: { kneeL: { flexion: -40 } } };
  const result = constrainPose(rig, p);
  assert.deepEqual(result.adjustments, [
    { joint: 'kneeL', channel: 'flexion', requested: -40, applied: 0 },
  ]);
  assert.equal(p.joints.kneeL.flexion, -40);
});
test('definition rejects ambiguous bones, disconnected parents, cycles and non-unit axes', () => {
  const root: JointDefinition = {
    id: 'root',
    parent: null,
    offset: ZERO,
    constraint: { kind: 'fixed' },
  };
  const child = (id: string, parent: string): JointDefinition => ({
    id,
    parent,
    offset: [0, 1, 0],
    constraint: { kind: 'fixed' },
  });
  assert.throws(() => defineRig('invalid', [root, root], []), /duplicate/);
  assert.throws(
    () => defineRig('invalid', [root, child('child', 'missing')], []),
    /unknown parent/,
  );
  assert.throws(() => defineRig('invalid', [root, child('a', 'b'), child('b', 'a')], []), /cycle/);
  assert.throws(
    () =>
      defineRig(
        'invalid',
        [
          root,
          {
            ...child('bad', 'root'),
            constraint: {
              kind: 'hinge',
              channel: { name: 'flexion', axis: [2, 0, 0], min: 0, max: 90 },
            },
          },
        ],
        [],
      ),
    /unit length/,
  );
  const ordered = defineRig(
    'valid',
    [child('child', 'root'), root],
    [{ id: 'end', joint: 'child', offset: [0, 1, 0] }],
  );
  assert.deepEqual(
    ordered.joints.map((j) => j.id),
    ['root', 'child'],
  );
  nearV(evaluatePose(ordered).markers.end, [0, 2, 0]);
});
