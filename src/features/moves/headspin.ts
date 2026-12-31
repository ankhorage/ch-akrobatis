import { humanoidRig } from '../rig/humanoid.ts';
import { axisAngle, Y, Z } from '../rig/math.ts';
import { defineMotion } from '../motion/motion.ts';

/** Coast from the supplied headspin.mov "Result" segment (17.56-18.18 s).
 * Frames 83..93 at 16 fps show one turn, after the hand-assisted entry:
 * front -> left profile -> back -> right profile -> front. Both knees
 * remain open and bent; the legs and lateral arms make small balance
 * corrections. The single camera does not resolve all depths, so joint
 * angles are estimates fitted to the visible poses on the existing rig.
 *
 * [seconds, unwrapped yaw, lumbar flex & bend,
 *   left/right hip flex, spread, twist & knee bend,
 *   left/right shoulder flex, spread, twist & elbow bend].
 * The terminal pose closes the cycle; adjacent seam rows match the
 * incoming/outgoing slopes so the spin does not hitch between loops.
 */
const headspinKeys = [
  [0, 0, 10, 0, [62, 50, -23, 82], [56, 51, -34, 96], [4, 100, -12, 26], [-4, 99, -12, 34]], // front
  [0.0625, -36, 11, 1, [63, 50, -22, 80], [57, 51, -33, 95], [5, 101, -11, 28], [-3, 100, -11, 33]],
  [0.125, -70, 12, 3, [65, 48, -20, 76], [60, 49, -31, 91], [10, 103, -8, 37], [-1, 101, -10, 28]], // left profile
  [0.1875, -108, 13, 4, [63, 49, -22, 79], [64, 48, -27, 86], [14, 104, -7, 43], [3, 99, -12, 25]],
  [0.25, -144, 12, 3, [60, 51, -27, 89], [66, 47, -22, 80], [8, 102, -10, 35], [7, 100, -10, 30]],
  [0.3125, -180, 10, 1, [57, 52, -34, 95], [65, 48, -23, 81], [2, 99, -14, 30], [9, 102, -8, 36]], // back
  [0.375, -216, 8, -2, [57, 51, -35, 96], [63, 49, -26, 85], [-4, 98, -15, 27], [12, 103, -7, 42]],
  [0.4375, -252, 7, -4, [59, 50, -32, 91], [62, 49, -29, 89], [-6, 98, -14, 24], [10, 103, -8, 42]], // right profile
  [0.5, -288, 8, -3, [60, 49, -29, 87], [58, 51, -34, 94], [0, 99, -13, 23], [2, 100, -12, 38]],
  [0.5625, -324, 9, -1, [61, 50, -24, 84], [55, 51, -35, 97], [3, 99, -13, 24], [-5, 98, -13, 35]],
  [0.625, -360, 10, 0, [62, 50, -23, 82], [56, 51, -34, 96], [4, 100, -12, 26], [-4, 99, -12, 34]], // front again
] as const;
export const headspin = defineMotion(humanoidRig, {
  id: 'headspin',
  loop: true,
  basePose: {
    root: { rotation: axisAngle(Z, 180) },
    joints: {
      forearmL: { pronation: 10 },
      forearmR: { pronation: 10 },
      wristL: { flexion: 8 },
      wristR: { flexion: 8 },
      ankleL: { dorsiflexion: -14 },
      ankleR: { dorsiflexion: -14 },
    },
  },
  channels: [
    { kind: 'rootRotation', axis: Y, space: 'world' },
    { kind: 'joint', joint: 'lumbar', channel: 'flexion' },
    { kind: 'joint', joint: 'lumbar', channel: 'sideBend' },
    { kind: 'joint', joint: 'neck', channel: 'flexion' },
    { kind: 'joint', joint: 'neck', channel: 'sideBend' },
    { kind: 'joint', joint: 'hipL', channel: 'flexion' },
    { kind: 'joint', joint: 'hipL', channel: 'abduction' },
    { kind: 'joint', joint: 'hipL', channel: 'axialRotation' },
    { kind: 'joint', joint: 'kneeL', channel: 'flexion' },
    { kind: 'joint', joint: 'hipR', channel: 'flexion' },
    { kind: 'joint', joint: 'hipR', channel: 'abduction' },
    { kind: 'joint', joint: 'hipR', channel: 'axialRotation' },
    { kind: 'joint', joint: 'kneeR', channel: 'flexion' },
    { kind: 'joint', joint: 'shoulderL', channel: 'flexion' },
    { kind: 'joint', joint: 'shoulderL', channel: 'abduction' },
    { kind: 'joint', joint: 'shoulderL', channel: 'axialRotation' },
    { kind: 'joint', joint: 'elbowL', channel: 'flexion' },
    { kind: 'joint', joint: 'shoulderR', channel: 'flexion' },
    { kind: 'joint', joint: 'shoulderR', channel: 'abduction' },
    { kind: 'joint', joint: 'shoulderR', channel: 'axialRotation' },
    { kind: 'joint', joint: 'elbowR', channel: 'flexion' },
  ],
  // Counteract lumbar balance corrections at the neck, keeping the head
  // axis vertical as the planted crown carries the entire turning figure.
  matrix: headspinKeys.map(([t, yaw, flex, bend, legL, legR, armL, armR]) => [
    t,
    yaw,
    flex,
    bend,
    -flex,
    -bend,
    ...legL,
    ...legR,
    ...armL,
    ...armR,
  ]),
  contacts: [{ marker: 'crown', target: [0, 0, 0], from: 0, to: 0.625 }],
  contactIK: { joints: [], allowRootTranslation: true },
});

/** Headspin Ball: the compact, hands-held shin pose from the supplied
 * second reference. The torso curls without tilting the crown axis;
 * hands were fitted to the outer shin surfaces using the generic IK.
 * Only the spin loops, not an entry into it. */
export const headspinBall = defineMotion(humanoidRig, {
  id: 'headspin-ball',
  loop: true,
  basePose: {
    root: { rotation: axisAngle(Z, 180) },
    joints: {
      lumbar: { flexion: 25 },
      thorax: { flexion: 15 },
      neck: { flexion: -35 },
      head: { flexion: -5 },
      hipL: { flexion: 120, abduction: 7 },
      hipR: { flexion: 120, abduction: 7 },
      kneeL: { flexion: 112 },
      kneeR: { flexion: 112 },
      ankleL: { dorsiflexion: -38 },
      ankleR: { dorsiflexion: -38 },
      toeL: { extension: -12 },
      toeR: { extension: -12 },
      clavicleL: { elevation: -14.9278852, protraction: 1.5237672 },
      clavicleR: { elevation: -14.9278852, protraction: 1.5237672 },
      shoulderL: { flexion: 27.0048696, abduction: 9.91663, axialRotation: -11.1800998 },
      shoulderR: { flexion: 27.0048696, abduction: 9.91663, axialRotation: -11.1800998 },
      elbowL: { flexion: 91.9143408 },
      elbowR: { flexion: 91.9143408 },
      forearmL: { pronation: 68.7512063 },
      forearmR: { pronation: 68.7512063 },
      wristL: { flexion: 30.6207345, deviation: 17.1143884 },
      wristR: { flexion: 30.6207345, deviation: 17.1143884 },
    },
  },
  channels: [{ kind: 'rootRotation', axis: Y, space: 'world' }],
  matrix: [
    [0, 0],
    [0.36, 360],
  ],
  contacts: [{ marker: 'crown', target: [0, 0, 0], from: 0, to: 0.36 }],
  contactIK: { joints: [], allowRootTranslation: true },
});

/** Pencil Headspin: straight, nearly closed legs and outstretched arms,
 * matching the vertical silhouette in the supplied reference. */
export const headspinPencil = defineMotion(humanoidRig, {
  id: 'headspin-pencil',
  loop: true,
  basePose: {
    root: { rotation: axisAngle(Z, 180) },
    joints: {
      shoulderL: { abduction: 90 },
      shoulderR: { abduction: 90 },
      elbowL: { flexion: 8 },
      elbowR: { flexion: 8 },
      hipL: { abduction: -4 },
      hipR: { abduction: -4 },
      ankleL: { dorsiflexion: -35 },
      ankleR: { dorsiflexion: -35 },
    },
  },
  channels: [{ kind: 'rootRotation', axis: Y, space: 'world' }],
  matrix: [
    [0, 0],
    [0.42, 360],
  ],
  contacts: [{ marker: 'crown', target: [0, 0, 0], from: 0, to: 0.42 }],
  contactIK: { joints: [], allowRootTranslation: true },
});
