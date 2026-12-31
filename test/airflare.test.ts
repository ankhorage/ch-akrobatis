import test from 'node:test';
import assert from 'node:assert/strict';
import {
  airflare,
  constrainPose,
  evaluateMotion,
  humanoidRig,
  length,
  rotate,
  sub,
  Z,
} from '../src/index.ts';

const rig = humanoidRig;

test('Airflare transfers from both hands to power-hand support, flies, catches on the opposite hand and replants at a new heading', () => {
  const supports = new Set<string>();
  let previousPelvis: readonly [number, number, number] | undefined;
  for (let i = 0; i <= 720; i++) {
    const time = (airflare.duration * i) / 720,
      frame = evaluateMotion(rig, airflare, time),
      p = frame.result,
      t = frame.sample.time;
    const pelvis = p.joints.pelvis.position;
    assert.ok(Math.hypot(pelvis[0], pelvis[2]) < 0.75, JSON.stringify({ t, pelvis }));
    if (previousPelvis)
      assert.ok(
        length(sub(pelvis, previousPelvis)) / (airflare.duration / 720) < 3.5,
        JSON.stringify({ t, pelvis }),
      );
    previousPelvis = pelvis;
    const expected = [
      ...(t < 0.15 || (t >= 1.1 && t < 1.95) || t >= 2.9 ? ['palmL'] : []),
      ...(t < 0.8 || (t >= 1.65 && t < 2.6) || t >= 3.45 ? ['palmR'] : []),
    ].join(',');
    assert.equal(
      frame.sample.contacts
        .map((c) => c.marker)
        .sort()
        .join(','),
      expected,
    );
    supports.add(expected);
    if (expected) {
      assert.ok(frame.ik?.converged, JSON.stringify({ t, residuals: frame.ik?.residuals }));
      for (const c of frame.sample.contacts) {
        assert.ok(c.marker);
        assert.ok(
          length(sub(p.markers[c.marker], c.target)) <= 0.00025,
          JSON.stringify({ t, marker: c.marker }),
        );
        assert.ok(
          -rotate(p.joints['hand' + c.marker.at(-1)].rotation, Z)[1] >
            Math.cos((10 * Math.PI) / 180),
          JSON.stringify({
            t,
            marker: c.marker,
            normal: rotate(p.joints['hand' + c.marker.at(-1)].rotation, Z),
          }),
        );
        const palm = p.markers[c.marker];
        assert.ok(
          Math.hypot(pelvis[0] - palm[0], pelvis[2] - palm[2]) < 0.55,
          JSON.stringify({ t, pelvis, palm }),
        );
      }
    } else assert.equal(frame.ik, undefined);
    for (const j of rig.joints) {
      assert.ok(p.joints[j.id].position[1] >= -0.002, JSON.stringify({ t, joint: j.id }));
      if (j.parent !== null)
        assert.ok(
          Math.abs(
            length(sub(p.joints[j.id].position, p.joints[j.parent].position)) - length(j.offset),
          ) < 1e-8,
        );
    }
    for (const [id, v] of Object.entries(p.markers))
      assert.ok(v[1] >= -0.002, JSON.stringify({ t, id, v }));
    assert.ok(
      p.joints.head.position[1] > 0.215,
      JSON.stringify({ t, head: p.joints.head.position }),
    );
    assert.ok(
      length(sub(p.joints.ankleL.position, p.joints.ankleR.position)) > 0.8,
      JSON.stringify({ t, ankles: [p.joints.ankleL.position, p.joints.ankleR.position] }),
    );
    assert.equal(constrainPose(rig, p.pose).adjustments.length, 0);
  }
  assert.deepEqual(supports, new Set(['palmL,palmR', 'palmR', '', 'palmL']));
  for (const time of [0.95, 2.75]) {
    const flight = evaluateMotion(rig, airflare, time).result;
    assert.ok(
      Object.values(flight.markers).every((v) => v[1] > 0.12),
      JSON.stringify({ time, palms: [flight.markers.palmL, flight.markers.palmR] }),
    );
  }
});

test('Airflare uses straight support arms, a leg scissor and a near-horizontal airborne torso', () => {
  for (const [time, side] of [
    [0.32, 'R'],
    [0.52, 'R'],
    [0.7, 'R'],
    [1.2, 'L'],
    [1.4, 'L'],
    [1.55, 'L'],
  ] as const) {
    const p = evaluateMotion(rig, airflare, time).result;
    assert.ok(
      p.pose.joints['elbow' + side].flexion < 25,
      JSON.stringify({ time, side, elbow: p.pose.joints['elbow' + side].flexion }),
    );
  }
  const before = evaluateMotion(rig, airflare, 0.4).result;
  const flight = evaluateMotion(rig, airflare, 0.95).result;
  const catchPose = evaluateMotion(rig, airflare, 1.25).result;
  assert.ok(before.joints.ankleL.position[1] > before.joints.ankleR.position[1] + 0.45);
  assert.ok(catchPose.joints.ankleR.position[1] > catchPose.joints.ankleL.position[1] + 0.45);
  assert.ok(before.markers.palmL[1] > 0.05);
  assert.ok(catchPose.markers.palmR[1] > 0.1);
  const torso = sub(flight.joints.head.position, flight.joints.pelvis.position);
  assert.ok(Math.abs(torso[1]) / length(torso) < 0.45, JSON.stringify({ torso }));
  // In the recorded orbit the hips stay relatively centered while the supporting
  // hand travels across the floor; measure the exchange, not an artificial hip lunge.
  assert.ok(length(sub(before.markers.palmR, catchPose.markers.palmL)) > 0.25);
});

test('Airflare has continuous joint positions at release, catch, replant and loop boundaries', () => {
  for (const t of [0, 0.15, 0.8, 1.1, 1.65, 1.8, 1.95, 2.6, 2.9, 3.45]) {
    const a = evaluateMotion(rig, airflare, t - 1e-7).result;
    const b = evaluateMotion(rig, airflare, t + 1e-7).result;
    for (const j of rig.joints)
      assert.ok(
        length(sub(a.joints[j.id].position, b.joints[j.id].position)) < 0.002,
        JSON.stringify({
          t,
          joint: j.id,
          delta: length(sub(a.joints[j.id].position, b.joints[j.id].position)),
        }),
      );
  }
  // Adjacent rows around each world-rotated half-pass seam must agree in
  // tangent as well as position. At the authored 80 Hz step, only a small
  // difference from continuous FK curvature is acceptable.
  const step = 0.0125;
  for (const t of [0, 1.8]) {
    const a = evaluateMotion(rig, airflare, t - step).result;
    const b = evaluateMotion(rig, airflare, t).result;
    const c = evaluateMotion(rig, airflare, t + step).result;
    for (const j of rig.joints) {
      const previous = sub(b.joints[j.id].position, a.joints[j.id].position);
      const next = sub(c.joints[j.id].position, b.joints[j.id].position);
      assert.ok(length(sub(next, previous)) / step < 0.5, JSON.stringify({ t, joint: j.id }));
    }
  }
});

test('Airflare finishes a closed two-pass turn with changing exact support points', () => {
  const a = evaluateMotion(rig, airflare, 0).result;
  const b = evaluateMotion(rig, airflare, 1.8).result;
  for (const j of rig.joints) {
    const [x, y, z] = a.joints[j.id].position;
    assert.ok(
      length(sub(b.joints[j.id].position, [-x, y, -z])) < 0.002,
      JSON.stringify({ joint: j.id }),
    );
  }
  const twist =
    airflare.channels.findIndex((c) => c.kind === 'rootRotation' && c.axis[1] === 1) + 1;
  const heading =
    airflare.channels.findIndex(
      (c, i) => i >= twist && c.kind === 'rootRotation' && c.axis[1] === 1,
    ) + 1;
  assert.ok(twist > 0 && heading > twist);
  assert.ok(Math.abs(airflare.matrix.at(-1)![twist] - airflare.matrix[0][twist] - 720) < 1e-6);
  assert.ok(Math.abs(airflare.matrix.at(-1)![heading] - airflare.matrix[0][heading] - 360) < 1e-6);
});
