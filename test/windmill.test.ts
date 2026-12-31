import test from 'node:test';
import assert from 'node:assert/strict';
import { evaluateMotion, humanoidRig, length, rotate, sub, windmill, Y, Z } from '../src/index.ts';

const rig = humanoidRig;
const supports = ['upperBack', 'shoulderSideL', 'shoulderSideR', 'palmL', 'palmR'];

test('Windmill rolls through changing floor supports with raised hips and an airborne straddle', () => {
  const lowest = new Set<string>();
  let highestHip = -Infinity,
    lowestHip = Infinity,
    largestScissor = 0;
  for (let i = 0; i < 480; i++) {
    const time = (windmill.duration * i) / 480;
    const { result: p } = evaluateMotion(rig, windmill, time);
    const support = supports.reduce((a, b) => (p.markers[a][1] < p.markers[b][1] ? a : b));
    lowest.add(support);
    assert.ok(
      p.markers[support][1] < 0.055,
      JSON.stringify({ time, support, height: p.markers[support][1] }),
    );
    assert.ok(
      p.joints.head.position[1] > 0.12,
      JSON.stringify({ time, head: p.joints.head.position }),
    );
    const hipHeight = p.joints.pelvis.position[1];
    highestHip = Math.max(highestHip, hipHeight);
    lowestHip = Math.min(lowestHip, hipHeight);
    for (const j of rig.joints) {
      assert.ok(p.joints[j.id].position[1] >= -0.001, JSON.stringify({ time, joint: j.id }));
      if (j.parent !== null)
        assert.ok(
          Math.abs(
            length(sub(p.joints[j.id].position, p.joints[j.parent].position)) - length(j.offset),
          ) < 1e-8,
        );
    }
    for (const [marker, point] of Object.entries(p.markers)) {
      assert.ok(point[1] >= -0.002, JSON.stringify({ time, marker, point }));
    }
    for (const s of ['L', 'R']) {
      assert.ok(p.markers['toeTip' + s][1] > 0.015);
      assert.ok(p.pose.joints['knee' + s].flexion <= 40.0001);
    }
    const a = p.joints.ankleL.position,
      b = p.joints.ankleR.position;
    largestScissor = Math.max(largestScissor, Math.abs(a[1] - b[1]));
    assert.ok(length(sub(a, b)) > 0.88, JSON.stringify({ time, straddle: length(sub(a, b)) }));
    assert.equal(p.adjustments.length, 0);
  }
  assert.ok(lowest.has('upperBack') && lowest.has('shoulderSideL') && lowest.has('shoulderSideR'));
  assert.ok(lowest.has('palmL') && lowest.has('palmR'));
  assert.ok(highestHip - lowestHip > 0.15);
  assert.ok(largestScissor > 0.6);
});

test('Windmill completes two axial rolls in the reference recurrence and closes its loop', () => {
  const first = evaluateMotion(rig, windmill, 0).result;
  let state: 'back' | 'front' = 'back',
    backPasses = 0,
    frontPasses = 0;
  for (let i = 0; i <= 480; i++) {
    const { result: p } = evaluateMotion(rig, windmill, (i * windmill.duration) / 480);
    const up = rotate(p.joints.thorax.rotation, Z)[1];
    const tilt = rotate(p.joints.thorax.rotation, Y)[1];
    // Measure axial rotation in the plane normal to the tilted trunk: a
    // nearly inverted front pass need not have a large absolute vertical normal.
    const chestUp = up / Math.sqrt(Math.max(1e-10, 1 - tilt * tilt));
    if (chestUp < -0.5 && state === 'back') {
      state = 'front';
      frontPasses++;
    }
    if (chestUp > 0.5 && state === 'front') {
      state = 'back';
      backPasses++;
    }
  }
  assert.equal(backPasses, 2, JSON.stringify({ backPasses, frontPasses }));
  assert.equal(frontPasses, 2, JSON.stringify({ backPasses, frontPasses }));
  const last = evaluateMotion(rig, windmill, windmill.duration - 1e-8).result;
  for (const j of rig.joints)
    assert.ok(
      length(sub(first.joints[j.id].position, last.joints[j.id].position)) < 2e-6,
      JSON.stringify({ joint: j.id }),
    );
  assert.equal(windmill.duration, 2.6);
  assert.ok(Math.abs(windmill.matrix.at(-1)![4] - windmill.matrix[0][4] + 360) < 1e-5);
  assert.ok(Math.abs(windmill.matrix.at(-1)![6] - windmill.matrix[0][6] - 720) < 1e-5);
});

test('Windmill matches incoming and outgoing joint velocities across the loop seam', () => {
  const dt = 0.0005;
  const before = evaluateMotion(rig, windmill, -dt).result;
  const start = evaluateMotion(rig, windmill, 0).result;
  const after = evaluateMotion(rig, windmill, dt).result;
  for (const j of rig.joints) {
    const incoming = sub(start.joints[j.id].position, before.joints[j.id].position);
    const outgoing = sub(after.joints[j.id].position, start.joints[j.id].position);
    const jump = length(sub(outgoing, incoming)) / dt;
    assert.ok(jump < 0.7, JSON.stringify({ joint: j.id, jump }));
  }
});

test('Windmill follows the reference support sequence twice and returns along its root path', () => {
  const phases: [[number, string], ...Array<[number, string]>] = [
    [0, 'upperBack'],
    [0.35, 'shoulderSideR'],
    [0.75, 'palmR'],
    [0.95, 'palmL'],
    [1.2, 'shoulderSideL'],
    [1.5, 'upperBack'],
    [1.75, 'shoulderSideR'],
    [2, 'palmR'],
    [2.15, 'palmL'],
    [2.45, 'shoulderSideL'],
  ];
  const start = evaluateMotion(rig, windmill, 0).result;
  for (const [time, expected] of phases) {
    const p = evaluateMotion(rig, windmill, time).result;
    const support = supports.reduce((a, b) => (p.markers[a][1] < p.markers[b][1] ? a : b));
    assert.equal(support, expected, JSON.stringify({ time, support }));
  }
  const front = evaluateMotion(rig, windmill, 0.75).result;
  const displacement = sub(front.joints.pelvis.position, start.joints.pelvis.position);
  assert.ok(Math.hypot(displacement[0], displacement[2]) > 0.06);
  assert.deepEqual(windmill.matrix.at(-1)!.slice(1, 4), windmill.matrix[0].slice(1, 4));
});
