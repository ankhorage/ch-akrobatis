import { humanoidRig } from '../rig/humanoid.ts';
import { Y } from '../rig/math.ts';
import { defineMotion } from '../motion/motion.ts';

/** 2000: the sustained two-palm rotation in the supplied 14.17.19 screen
 * recording, from approximately 5.50–6.875s in the slow sequence.
 * The repeat at 11s shows the same tight-leg rotation at dance speed.
 * Preserve the fixed lower palm and stacked upper palm; bow the arms
 * around the tucked head and keep the ankles close, with paired knee
 * flexion/extension and small asymmetric corrections. No entry or exit
 * is repeated in the loop. Depth and joint angles are estimated from video.
 */
export const twoThousand = defineMotion(humanoidRig, {
  id: '2000',
  loop: true,
  basePose: {
    root: {
      rotation: [-0.0010215476725813, -0.060281909893601, 0.99803757494669, -0.016912917384916],
    },
    joints: {
      lumbar: { flexion: -13.874523825078, sideBend: 0 },
      thorax: { flexion: 5.85100106164, sideBend: 0 },
      neck: { flexion: 35, sideBend: 0 },
      clavicleL: { elevation: 21.054446565196, protraction: -13.266334875656 },
      shoulderL: {
        flexion: 132.94110873888,
        abduction: -15.039087075321,
        axialRotation: 3.7755780691103,
      },
      elbowL: { flexion: 31.029409364059 },
      forearmL: { pronation: -84.990590862324 },
      wristL: { flexion: -74.801601875444, deviation: 1.4537701329546 },
      clavicleR: { elevation: 27.738383317542, protraction: -12.196782324814 },
      shoulderR: {
        flexion: 131.50596959612,
        abduction: 38.39808712962,
        axialRotation: -25.968355603668,
      },
      elbowR: { flexion: 19.871327725187 },
      forearmR: { pronation: -84.898132705507 },
      wristR: { flexion: -74.511154477798, deviation: 2.2771695737895 },
      ankleL: { dorsiflexion: -15 },
      toeL: { extension: -10 },
      ankleR: { dorsiflexion: -15 },
      toeR: { extension: -10 },
    },
  },
  channels: [
    { kind: 'rootRotation', axis: Y, space: 'world' },
    { kind: 'joint', joint: 'hipL', channel: 'flexion' },
    { kind: 'joint', joint: 'hipL', channel: 'abduction' },
    { kind: 'joint', joint: 'hipL', channel: 'axialRotation' },
    { kind: 'joint', joint: 'kneeL', channel: 'flexion' },
    { kind: 'joint', joint: 'hipR', channel: 'flexion' },
    { kind: 'joint', joint: 'hipR', channel: 'abduction' },
    { kind: 'joint', joint: 'hipR', channel: 'axialRotation' },
    { kind: 'joint', joint: 'kneeR', channel: 'flexion' },
  ],
  // Back -> profile -> front -> opposite profile -> back; matched seam tangents.
  matrix: [
    [0, 180, 6, -3, -14, 8, 7, -2, -16, 9],
    [0.05, 212.72727272727, 7, -2.5, -15, 9, 8, -1.5, -17, 10],
    [0.1, 245.45454545455, 12, -1, -21, 15, 15, 0, -21, 17],
    [0.15, 278.18181818182, 17, 0, -23, 22, 18, 1, -24, 24],
    [0.2, 310.90909090909, 12, -1, -20, 17, 14, 0, -23, 19],
    [0.25, 343.63636363636, 8, -1.5, -18, 11, 11, -0.5, -21, 15],
    [0.275, 360, 8, -2, -17, 10, 10, -1, -20, 13],
    [0.33, 396, 10, -1, -20, 14, 11, 0, -22, 15],
    [0.385, 432, 15, 0, -24, 22, 16, 1, -24, 23],
    [0.44, 468, 12, -1, -21, 17, 13, 0, -21, 19],
    [0.5, 507.27272727273, 5, -3.5, -13, 7, 6, -2.5, -15, 8],
    [0.55, 540, 6, -3, -14, 8, 7, -2, -16, 9],
  ],
  contacts: [
    { marker: 'palmR', target: [0, 0, 0], from: 0, to: 0.55 },
    { marker: 'palmL', target: [0, 0.05, 0], from: 0, to: 0.55 },
  ],
  contactIK: { joints: [], allowRootTranslation: true, tolerance: 1e-8 },
});
