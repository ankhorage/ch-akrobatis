import { defineMotion } from '../motion/motion.ts';
import { humanoidRig } from '../rig/humanoid.ts';

import {
  localRollChannels,
  rootPositionChannels,
  sideChannels,
  spineChannels,
} from './constants/channels.ts';
import matrix from './data/flare.json' with { type: 'json' };

// Reference: supplied flare.mov, approximately 16.09–17.09 s, with
// oblique and rear views used to resolve the front/rear torso roll.
// Side kick -> front straddle -> opposite side kick -> low rear sweep.
// Local axial counter-rotation follows the pelvis orbit without spinning
// the dancer's chest as a rigid, continuously supine body. The last and
// first three samples match the seam tangent. Retiming the surrounding single-hand
// sweep spreads the fastest leg movement over more frames, preserving every pose
// and the duration/contact windows of the reference cycle.
const channels = [
  ...rootPositionChannels,
  ...localRollChannels,
  ...spineChannels.lumbar.full,
  ...spineChannels.thorax.full,
  ...spineChannels.neck.full,
  ...sideChannels.L.fullArm,
  ...sideChannels.L.fullLeg,
  ...sideChannels.R.fullArm,
  ...sideChannels.R.fullLeg,
];

export const flare = defineMotion(humanoidRig, {
  id: 'flare',
  loop: true,
  basePose: { joints: { toeL: { extension: -10 }, toeR: { extension: -10 } } },
  channels,
  matrix,
  contacts: [
    { marker: 'palmR', target: [0.19, 0, 0], from: 0, to: 0.3333333333333333 },
    { marker: 'palmR', target: [0.19, 0, 0], from: 0.75, to: 1 },
    { marker: 'palmL', target: [-0.19, 0, 0], from: 0.25, to: 0.8333333333333334 },
  ],
  contactIK: {
    joints: [
      'clavicleL',
      'shoulderL',
      'elbowL',
      'forearmL',
      'wristL',
      'clavicleR',
      'shoulderR',
      'elbowR',
      'forearmR',
      'wristR',
    ],
    allowRootTranslation: true,
    tolerance: 0.0005,
    maxIterations: 30,
  },
});
