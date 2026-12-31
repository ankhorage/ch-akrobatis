import { defineMotion } from '../motion/motion.ts';
import { humanoidRig } from '../rig/humanoid.ts';

/**
 * Stable Ninety (1990) from 1990.mov, 2.01–2.35s: one full turn after
 * the entry and gathering of the legs. The free arm stays tucked across
 * the torso and both legs remain close to the almost vertical spin axis.
 * The support arm is extended and its flat palm is the fixed world pivot.
 * Single-camera depth and joint angles are reconstructed, not measured mocap.
 */
export const nineteenNinety = defineMotion(humanoidRig, {
  id: '1990',
  loop: true,
  basePose: {
    root: {
      rotation: [
        0.3003193589601114, -0.010805854371339796, 0.9528398290660799, -0.042282103665934455,
      ],
    },
    joints: {
      hipL: { flexion: 5, abduction: -5, axialRotation: 0 },
      hipR: { flexion: 8, abduction: -4, axialRotation: 0 },
      kneeL: { flexion: 5 },
      kneeR: { flexion: 10 },
      ankleL: { dorsiflexion: -35, inversion: 0 },
      ankleR: { dorsiflexion: -32, inversion: 0 },
      toeL: { extension: -10 },
      toeR: { extension: -10 },
      clavicleR: { elevation: 34.99815494079239, protraction: -0.20535742085099157 },
      shoulderR: {
        abduction: 154.9937287535293,
        axialRotation: 47.392722195230135,
        flexion: 1.394290886931054,
      },
      forearmR: { pronation: 44.95539594235707 },
      wristR: { flexion: -74.99960856791438, deviation: -0.09692442082294185 },
      clavicleL: { elevation: 33.64109575539688, protraction: -5.518848634026432 },
      shoulderL: {
        flexion: 24.87096246910494,
        abduction: -26.846223747030116,
        axialRotation: 59.13704108053776,
      },
      elbowL: { flexion: 125.3969019317925 },
      forearmL: { pronation: -19.99986347095576 },
      wristL: { deviation: 0, flexion: 10 },
      elbowR: { flexion: 0 },
    },
  },
  channels: [
    { kind: 'rootRotation', axis: [0, 1, 0], space: 'world' },
    { channel: 'flexion', joint: 'hipL', kind: 'joint' },
    { channel: 'abduction', joint: 'hipL', kind: 'joint' },
    { channel: 'flexion', joint: 'hipR', kind: 'joint' },
    { channel: 'abduction', joint: 'hipR', kind: 'joint' },
    { channel: 'flexion', joint: 'kneeL', kind: 'joint' },
    { channel: 'flexion', joint: 'kneeR', kind: 'joint' },
  ],
  matrix: [
    // seconds, turn, left and right hip flexion/adduction, knee flexion
    [0, 0, 5, -5, 8, -4, 5, 10],
    [1 / 24, 45, 4, -5, 9, -4.5, 5, 11],
    [2 / 24, 90, 4, -4.5, 10, -5, 6, 13],
    [3 / 24, 135, 5, -4, 10, -5.5, 8, 14],
    [4 / 24, 180, 6, -4.5, 9, -5, 8, 12],
    [5 / 24, 225, 7, -5, 8, -4.5, 6, 10],
    [6 / 24, 270, 6, -5.5, 7, -4, 5, 8],
    [7 / 24, 315, 5, -5.5, 7, -3.5, 4, 9],
    [1 / 3, 360, 5, -5, 8, -4, 5, 10],
  ],
  contacts: [{ marker: 'palmR', target: [0, 0, 0], from: 0, to: 1 / 3 }],
  contactIK: { joints: [], allowRootTranslation: true },
});
