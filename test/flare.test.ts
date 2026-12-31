import test from 'node:test';
import assert from 'node:assert/strict';
import {
  evaluateMotion,
  flare,
  humanoidRig,
  length,
  sub,
  scale,
  rotate,
  Z,
  constrainPose,
} from '../src/index.ts';
const rig = humanoidRig;
test('Flare maintains alternating planted palms and airborne, straddled legs throughout its loop', () => {
  const supportCounts = new Set<string>();
  const pelvisHeights: number[] = [];
  for (let i = 0; i <= 240; i++) {
    const time = (flare.duration * i) / 240;
    const frame = evaluateMotion(rig, flare, time),
      p = frame.result;
    const contacts = frame.sample.contacts
      .map((t) => t.marker)
      .sort()
      .join(',');
    supportCounts.add(contacts);
    assert.ok(frame.ik?.converged, JSON.stringify({ time, residuals: frame.ik?.residuals }));
    pelvisHeights.push(p.joints.pelvis.position[1]);
    // A point contact alone can converge while the hand intersects the floor.
    for (const side of ['L', 'R']) {
      assert.ok(
        p.markers['fingertips' + side][1] > 0.005,
        JSON.stringify({ time, side, fingertip: p.markers['fingertips' + side] }),
      );
      if (frame.sample.contacts.some((c) => c.marker === 'palm' + side)) {
        const normal = rotate(p.joints['hand' + side].rotation, Z);
        assert.ok(
          normal[1] < -Math.cos((8 * Math.PI) / 180),
          JSON.stringify({ time, side, normal }),
        );
        assert.ok(
          p.pose.joints['elbow' + side].flexion < 30,
          JSON.stringify({ time, side, elbow: p.pose.joints['elbow' + side].flexion }),
        );
      }
    }
    for (const r of frame.ik!.residuals)
      assert.ok(r.distance <= 0.0005, JSON.stringify({ time, r }));
    for (const id of [
      'pelvis',
      'head',
      'elbowL',
      'elbowR',
      'wristL',
      'wristR',
      'handL',
      'handR',
      'ankleL',
      'ankleR',
    ]) {
      assert.ok(
        p.joints[id].position[1] >= -0.002,
        JSON.stringify({ time, id, p: p.joints[id].position }),
      );
    }
    for (const id of [
      'crown',
      'heelL',
      'heelR',
      'ballOfFootL',
      'ballOfFootR',
      'toeTipL',
      'toeTipR',
    ]) {
      assert.ok(p.markers[id][1] > 0.03, JSON.stringify({ time, id, p: p.markers[id] }));
    }
    assert.ok(
      length(sub(p.joints.ankleL.position, p.joints.ankleR.position)) > 1,
      JSON.stringify({
        time,
        legs: length(sub(p.joints.ankleL.position, p.joints.ankleR.position)),
      }),
    );
    assert.equal(constrainPose(rig, p.pose).adjustments.length, 0);
    for (const j of rig.joints)
      if (j.parent !== null) {
        assert.ok(
          Math.abs(
            length(sub(p.joints[j.id].position, p.joints[j.parent].position)) - length(j.offset),
          ) < 1e-8,
        );
      }
  }
  assert.deepEqual(supportCounts, new Set(['palmL,palmR', 'palmR', 'palmL']));
  assert.ok(
    Math.max(...pelvisHeights) - Math.min(...pelvisHeights) > 0.12,
    'pelvis rises during the rear sweep',
  );
});
test('Flare follows the reference cycle: right support, front V, left support, rear sweep', () => {
  const phases = [0, 0.29, 0.44, 0.79].map((t) => evaluateMotion(rig, flare, t));
  const expected = ['palmR', 'palmL,palmR', 'palmL', 'palmL,palmR'];
  phases.forEach((f, i) =>
    assert.equal(
      f.sample.contacts
        .map((c) => c.marker)
        .sort()
        .join(','),
      expected[i],
    ),
  );
  const [sideR, front, sideL, rear] = phases.map((f) => f.result);
  // The front pass is chest-up; in the rear pass the chest rotates toward the floor.
  const normal = (p: typeof front) => rotate(p.joints.thorax.rotation, Z);
  assert.ok(normal(front)[1] > 0.35, JSON.stringify({ front: normal(front) }));
  assert.ok(normal(rear)[1] < -0.55, JSON.stringify({ rear: normal(rear) }));
  // Both feet rise into a straddled V at the front hand change.
  for (const side of ['L', 'R']) {
    assert.ok(front.joints['ankle' + side].position[1] > front.joints.pelvis.position[1] + 0.3);
  }
  const meanFootHeight = (p: typeof front) =>
    (p.joints.ankleL.position[1] + p.joints.ankleR.position[1]) / 2;
  assert.ok(meanFootHeight(front) - meanFootHeight(rear) > 0.35);
  // The unloaded hand releases during each side pass.
  assert.ok(sideR.markers.palmL[1] > 0.2);
  assert.ok(sideL.markers.palmR[1] > 0.2);
  // The pelvis travels to either side and from front to rear, rather than spinning in place.
  assert.ok(sideR.joints.head.position[0] - sideR.joints.pelvis.position[0] > 0.25);
  assert.ok(sideL.joints.pelvis.position[0] - sideL.joints.head.position[0] > 0.25);
  assert.ok(front.joints.pelvis.position[2] - rear.joints.pelvis.position[2] > 0.4);
});
test('Flare alternates a high kick with a low straight sweeping leg', () => {
  for (const [time, highSide, lowSide] of [
    [0, 'L', 'R'],
    [0.44, 'R', 'L'],
  ] as const) {
    const p = evaluateMotion(rig, flare, time).result;
    const high = p.joints['ankle' + highSide].position;
    const low = p.joints['ankle' + lowSide].position;
    const pelvis = p.joints.pelvis.position;
    assert.ok(pelvis[1] > 0.25);
    assert.ok(high[1] > p.markers.crown[1] + 0.2);
    assert.ok(high[1] - low[1] > 0.6);
    assert.ok(low[1] - pelvis[1] < 0.2);
    assert.ok(Math.hypot(low[0] - pelvis[0], low[2] - pelvis[2]) > 0.6);
    assert.ok(p.pose.joints['knee' + highSide].flexion < 20);
  }
});
test('Flare is continuous at the support switches and at the loop seam', () => {
  for (const t of [0, 0.25, 1 / 3, 0.75, 5 / 6]) {
    const before = evaluateMotion(rig, flare, t - 1e-6).result;
    const after = evaluateMotion(rig, flare, t + 1e-6).result;
    for (const j of rig.joints) {
      const distance = length(sub(before.joints[j.id].position, after.joints[j.id].position));
      assert.ok(distance < 0.006, JSON.stringify({ t, joint: j.id, distance }));
    }
  }
});

test('Flare joins the loop with matching one-sided joint velocities', () => {
  const dt = 0.0005;
  const [before, at, after] = [-dt, 0, dt].map((t) => evaluateMotion(rig, flare, t).result);
  for (const joint of rig.joints) {
    const id = joint.id;
    const incoming = scale(sub(at.joints[id].position, before.joints[id].position), 1 / dt);
    const outgoing = scale(sub(after.joints[id].position, at.joints[id].position), 1 / dt);
    assert.ok(length(sub(incoming, outgoing)) < 0.5, JSON.stringify({ id, incoming, outgoing }));
  }
});

test('Flare distributes the fast leg sweep around the wrap without a velocity spike', () => {
  const dt = 1 / 120;
  for (let i = -6; i < 6; i++) {
    const a = evaluateMotion(rig, flare, i * dt).result;
    const b = evaluateMotion(rig, flare, (i + 1) * dt).result;
    for (const side of ['L', 'R']) {
      const id = 'ankle' + side;
      const speed = length(sub(b.joints[id].position, a.joints[id].position)) / dt;
      assert.ok(speed < 18.5, JSON.stringify({ time: i * dt, id, speed }));
    }
  }
});

test('Flare eases into the front two-palm catch without a sudden pelvis drop or joint velocity break', () => {
  const catchTime = 0.25;
  const dt = 1 / 120;
  const [before, at, after] = [catchTime - dt, catchTime, catchTime + dt].map(
    (t) => evaluateMotion(rig, flare, t).result,
  );
  const incoming = (at.joints.pelvis.position[1] - before.joints.pelvis.position[1]) / dt;
  const outgoing = (after.joints.pelvis.position[1] - at.joints.pelvis.position[1]) / dt;
  assert.ok(Math.abs(incoming - outgoing) < 1.2, JSON.stringify({ incoming, outgoing }));
  assert.ok(
    length(sub(at.markers.palmL, before.markers.palmL)) / dt < 1.1,
    'second palm decelerates before landing',
  );
  const h = 0.0005;
  const [a, b, c] = [catchTime - h, catchTime, catchTime + h].map(
    (t) => evaluateMotion(rig, flare, t).result,
  );
  for (const joint of rig.joints) {
    const id = joint.id;
    const incoming = scale(sub(b.joints[id].position, a.joints[id].position), 1 / h);
    const outgoing = scale(sub(c.joints[id].position, b.joints[id].position), 1 / h);
    assert.ok(length(sub(incoming, outgoing)) < 0.5, JSON.stringify({ id, incoming, outgoing }));
  }
});
