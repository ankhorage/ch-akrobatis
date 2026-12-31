import { defineMotion } from '../motion/motion.ts';
import { humanoidRig } from '../rig/humanoid.ts';

import {
  aerialRotationChannels,
  rootPositionChannels,
  sideChannels,
  spineChannels,
} from './constants/channels.ts';
import firstPass from './data/airflare.json' with { type: 'json' };

/**
 * Airflare retargeted from airflare.mov (outdoor take, 0.267–3.667 s;
 * following pass checked at 4–6 s). The source is slow playback; each
 * power/recovery pass is normalized to 1.8 s. Observed landmarks show the
 * torso becoming almost horizontal, the initially high leg sweeping out,
 * the other leg whipping upward, both palms leaving the floor, the
 * opposite palm catching, then the first palm replanting at a new heading.
 * The second pass rotates the first by 180 degrees around world up to
 * preserve changing support positions in a closed loop. Source depth,
 * hand orientation and playback scale are estimates, not measured mocap.
 */
const channels = [
  ...rootPositionChannels,
  ...aerialRotationChannels,
  ...spineChannels.lumbar.full,
  ...spineChannels.thorax.full,
  ...spineChannels.neck.swing,
  ...sideChannels.L.fullArm,
  ...sideChannels.L.leg,
  ...sideChannels.R.fullArm,
  ...sideChannels.R.leg,
];

// Rotate the second pass about world up. This preserves the local pose while
// moving the support contacts to the other side of the orbit.
const matrix: readonly (readonly number[])[] = [
  ...firstPass,
  ...firstPass.map(([time, x, y, z, twist, pitch, roll, heading, ...angles]) => [
    time + 1.8,
    -x,
    y,
    -z,
    twist + 360,
    pitch,
    roll,
    heading + 180,
    ...angles,
  ]),
  [
    3.6,
    ...firstPass[0].slice(1, 4),
    firstPass[0][4] + 720,
    ...firstPass[0].slice(5, 7),
    firstPass[0][7] + 360,
    ...firstPass[0].slice(8),
  ],
];
export const airflare = defineMotion(humanoidRig, {
  id: 'airflare',
  loop: true,
  basePose: {
    joints: {
      ankleL: { dorsiflexion: -24 },
      toeL: { extension: -10 },
      ankleR: { dorsiflexion: -24 },
      toeR: { extension: -10 },
    },
  },
  channels,
  matrix,
  contacts: [
    { marker: 'palmR', target: [0.4, 0, 0.02], from: 0, to: 0.8 },
    { marker: 'palmL', target: [-0.05, 0, -0.22], from: 0, to: 0.15 },
    { marker: 'palmL', target: [0.05, 0, 0.22], from: 1.1, to: 1.95 },
    { marker: 'palmR', target: [-0.4, 0, -0.02], from: 1.65, to: 2.6 },
    { marker: 'palmL', target: [-0.05, 0, -0.22], from: 2.9, to: 3.6 },
    { marker: 'palmR', target: [0.4, 0, 0.02], from: 3.45, to: 3.6 },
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
    tolerance: 0.00025,
    maxIterations: 40,
  },
});
