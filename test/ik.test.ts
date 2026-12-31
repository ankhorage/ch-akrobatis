import test from 'node:test';
import assert from 'node:assert/strict';
import {
  solveIK,
  humanoidRig,
  evaluatePose,
  defineRig,
  Z,
  ZERO,
  length,
  sub,
  axisAngle,
  Y,
  constrainPose,
} from '../src/index.ts';
import type { Vec3, Pose, JointConstraint } from '../src/index.ts';

const rig = humanoidRig;
const near = (a: Vec3, b: Vec3, tolerance = 0.0001) =>
  assert.ok(length(sub(a, b)) < tolerance, JSON.stringify({ a, b }));
test('marker and joint targets reach attainable locations with locked root and other joints', () => {
  const desired = evaluatePose(rig, {
    joints: { shoulderR: { flexion: 40, abduction: 50 }, elbowR: { flexion: 70 } },
  });
  const input: Pose = { joints: { kneeL: { flexion: 44 } } };
  const solution = solveIK(
    rig,
    input,
    [
      { marker: 'palmR', target: desired.markers.palmR },
      { joint: 'elbowR', target: desired.joints.elbowR.position },
    ],
    { joints: ['shoulderR', 'elbowR'] },
  );
  assert.ok(solution.converged, JSON.stringify(solution.residuals));
  near(solution.result.markers.palmR, desired.markers.palmR);
  near(solution.result.joints.elbowR.position, desired.joints.elbowR.position);
  near(solution.result.pose.root.position, ZERO);
  assert.equal(solution.result.pose.joints.kneeL.flexion, 44);
  assert.deepEqual(input, { joints: { kneeL: { flexion: 44 } } });
});
test('default ancestry solves simultaneous independent targets without changing unrelated limbs', () => {
  const desired = evaluatePose(rig, {
    joints: {
      shoulderL: { flexion: 55, abduction: 25 },
      elbowL: { flexion: 65 },
      hipR: { flexion: 30, abduction: 20 },
      kneeR: { flexion: 70 },
    },
  });
  const solved = solveIK(rig, {}, [
    { marker: 'palmL', target: desired.markers.palmL },
    { marker: 'ballOfFootR', target: desired.markers.ballOfFootR },
  ]);
  assert.ok(
    solved.converged,
    JSON.stringify({
      residuals: solved.residuals,
      joints: solved.result.pose.joints,
      iterations: solved.iterations,
    }),
  );
  assert.equal(solved.result.pose.joints.shoulderR.flexion, 0);
  assert.equal(solved.result.pose.joints.hipL.flexion, 0);
  for (const j of rig.joints)
    if (j.parent !== null) {
      assert.ok(
        Math.abs(
          length(
            sub(solved.result.joints[j.id].position, solved.result.joints[j.parent].position),
          ) - length(j.offset),
        ) < 1e-8,
      );
    }
  assert.equal(constrainPose(rig, solved.result.pose).adjustments.length, 0);
});
test('bounded and locked targets fail explicitly without exceeding constraints', () => {
  const desired = evaluatePose(rig, { joints: { elbowL: { flexion: 150 } } });
  const solution = solveIK(rig, {}, [{ marker: 'palmL', target: [10, 10, 10] }], {
    joints: ['elbowL'],
  });
  assert.equal(solution.converged, false);
  assert.ok(Number.isFinite(solution.residuals[0].distance));
  assert.ok(
    solution.result.pose.joints.elbowL.flexion >= 0 &&
      solution.result.pose.joints.elbowL.flexion <= 150,
  );
  const limited = solveIK(rig, {}, [{ marker: 'palmL', target: desired.markers.palmL }], {
    joints: ['elbowL'],
  });
  assert.ok(limited.converged);
  const locked = solveIK(rig, {}, [{ marker: 'palmL', target: [1, 2, 3] }], { joints: [] });
  assert.equal(locked.converged, false);
  assert.equal(locked.iterations, 0);
});
test('root translation solves exact single contact or weighted inconsistent contacts with unchanged angles', () => {
  const pose = { root: { rotation: axisAngle(Y, 123) }, joints: { kneeL: { flexion: 60 } } };
  const p = evaluatePose(rig, pose);
  const single = solveIK(rig, pose, [{ marker: 'crown', target: ZERO }], {
    joints: [],
    allowRootTranslation: true,
  });
  near(single.result.markers.crown, ZERO, 1e-10);
  assert.deepEqual(single.result.pose.joints, p.pose.joints);
  assert.deepEqual(single.result.pose.root.rotation, p.pose.root.rotation);
  const a = solveIK(
    rig,
    {},
    [
      { joint: 'pelvis', target: [2, 0, 0], weight: 3 },
      { joint: 'pelvis', target: [-2, 0, 0] },
    ],
    { joints: [], allowRootTranslation: true },
  );
  near(a.result.pose.root.position, [1, 0, 0]);
  assert.equal(a.converged, false);
});
test('solver works on a non-humanoid chain and shortens a straight singular chain', () => {
  const hinge: JointConstraint = {
    kind: 'hinge',
    channel: { name: 'angle', axis: Z, min: -150, max: 150 },
  };
  const chain = defineRig(
    'chain',
    [
      { id: 'root', parent: null, offset: ZERO, constraint: { kind: 'fixed' } },
      { id: 'a', parent: 'root', offset: ZERO, constraint: hinge },
      { id: 'b', parent: 'a', offset: [1, 0, 0], constraint: hinge },
    ],
    [{ id: 'tip', joint: 'b', offset: [1, 0, 0] }],
  );
  const solution = solveIK(chain, {}, [{ marker: 'tip', target: [1.7, 0, 0] }]);
  assert.ok(solution.converged, JSON.stringify(solution.residuals));
});
test('invalid targets, locks and options fail explicitly', () => {
  assert.throws(() => solveIK(rig, {}, []), /requires/);
  assert.throws(() => solveIK(rig, {}, [{ marker: 'missing', target: ZERO }]), /unknown IK marker/);
  assert.throws(() => solveIK(rig, {}, [{ joint: 'missing', target: ZERO }]), /unknown IK joint/);
  assert.throws(() => solveIK(rig, {}, [{ marker: 'crown', target: ZERO, weight: 0 }]), /positive/);
  assert.throws(() => solveIK(rig, {}, [{ marker: 'crown', target: [NaN, 0, 0] }]), /finite/);
  assert.throws(
    () => solveIK(rig, {}, [{ marker: 'crown', target: ZERO }], { joints: ['missing'] }),
    /unknown IK joint/,
  );
  assert.throws(
    () => solveIK(rig, {}, [{ marker: 'crown', target: ZERO }], { maxIterations: -1 }),
    /invalid IK options/,
  );
});
