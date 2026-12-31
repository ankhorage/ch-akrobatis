import { defineMotion } from '../motion/motion.ts';
import { humanoidRig } from '../rig/humanoid.ts';
import { axisAngle, X, Y } from '../rig/math.ts';

/** Backspin with open arms, alternating extended leg sweeps and a curled torso.
 * The upper back is the support pivot; the limbs stay off the floor. */
export const backspinOpen = defineMotion(humanoidRig, {
  id: 'backspin-open',
  loop: true,
  basePose: {
    root: { rotation: axisAngle(X, -110) },
    joints: {
      lumbar: { flexion: 18 },
      thorax: { flexion: 12 },
      neck: { flexion: 16 },
      shoulderL: { abduction: 82 },
      shoulderR: { abduction: 86 },
      hipL: { abduction: 44 },
      hipR: { abduction: 46 },
      ankleL: { dorsiflexion: -35 },
      ankleR: { dorsiflexion: -35 },
      toeL: { extension: -10 },
      toeR: { extension: -10 },
    },
  },
  channels: [
    { kind: 'rootRotation', axis: Y, space: 'world' },
    { channel: 'flexion', joint: 'hipL', kind: 'joint' },
    { channel: 'flexion', joint: 'kneeL', kind: 'joint' },
    { channel: 'flexion', joint: 'hipR', kind: 'joint' },
    { channel: 'flexion', joint: 'kneeR', kind: 'joint' },
    { channel: 'flexion', joint: 'shoulderL', kind: 'joint' },
    { channel: 'flexion', joint: 'elbowL', kind: 'joint' },
    { channel: 'flexion', joint: 'shoulderR', kind: 'joint' },
    { channel: 'flexion', joint: 'elbowR', kind: 'joint' },
  ],
  matrix: [
    [0, 0, 32, 20, 20, 32, 32, 14, 18, 18],
    [0.3, 90, 44, 22, 14, 32, 45, 12, 12, 18],
    [0.6, 180, 22, 35, 36, 18, 16, 22, 32, 12],
    [0.9, 270, 14, 35, 42, 22, 20, 15, 36, 14],
    [1.2, 360, 32, 20, 20, 32, 32, 14, 18, 18],
  ],
  contacts: [{ marker: 'upperBack', target: [0, 0, 0], from: 0, to: 1.2 }],
  contactIK: { joints: [], allowRootTranslation: true },
});

/** Backspin Päckli: knees gathered over the chest, shins raised and the palms
 * fitted against their respective shin surfaces. The fixed tucked pose keeps
 * the grip through a faster revolution; this is choreography, not dynamics. */
export const backspinPack = defineMotion(humanoidRig, {
  id: 'backspin-pack',
  loop: true,
  basePose: {
    root: { rotation: axisAngle(X, -120) },
    joints: {
      lumbar: { flexion: 25 },
      thorax: { flexion: 15 },
      neck: { flexion: 24 },
      hipL: { abduction: 7, flexion: 120 },
      hipR: { abduction: 7, flexion: 120 },
      kneeL: { flexion: 85 },
      kneeR: { flexion: 85 },
      ankleL: { dorsiflexion: -10 },
      ankleR: { dorsiflexion: -10 },
      toeL: { extension: -12 },
      toeR: { extension: -12 },
      // Position IK fitted these mirrored arms to the outer shin surfaces.
      clavicleL: { elevation: -14.9391, protraction: 2.6983 },
      clavicleR: { elevation: -14.9391, protraction: 2.6983 },
      shoulderL: { flexion: 38.3717, abduction: 10.9641, axialRotation: -12.0193 },
      shoulderR: { flexion: 38.3717, abduction: 10.9641, axialRotation: -12.0193 },
      elbowL: { flexion: 93.9266 },
      elbowR: { flexion: 93.9266 },
      forearmL: { pronation: 68.2928 },
      forearmR: { pronation: 68.2928 },
      wristL: { deviation: 18.6305, flexion: 29.0936 },
      wristR: { deviation: 18.6305, flexion: 29.0936 },
    },
  },
  channels: [{ kind: 'rootRotation', axis: Y, space: 'world' }],
  matrix: [
    [0, 0],
    [0.65, 360],
  ],
  contacts: [{ marker: 'upperBack', target: [0, 0, 0], from: 0, to: 0.65 }],
  contactIK: { joints: [], allowRootTranslation: true },
});
