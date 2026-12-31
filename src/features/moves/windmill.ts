import { defineMotion } from '../motion/motion.ts';
import { humanoidRig } from '../rig/humanoid.ts';

import {
  localRollChannels,
  rootPositionChannels,
  sideChannels,
  spineChannels,
} from './constants/channels.ts';
import matrix from './data/windmill.json' with { type: 'json' };

/**
 * Windmill reconstructed from the 0.48–3.08s interval of the new reference
 * (Screen Recording 2026-12-31 at 14.21.18.mov), with 26 observed poses.
 * Two continuous axial rolls recur after one full change of world heading.
 * The high/low leg sweep follows the traced ankle and knee trajectories;
 * rolling shoulder/back support transitions through the front hand push.
 * Root translation follows the dancer's path, with small source drift
 * removed to close the spatial loop. Hidden depth is inferred from the
 * joint limits and changing ground contacts, not captured 3D mocap.
 * A periodic curve is sampled at 60 Hz; floor clearance is authored into
 * the root track so no stationary IK target can pin the rolling breaker.
 */
export const windmill = defineMotion(humanoidRig, {
  id: 'windmill',
  loop: true,
  basePose: { joints: { toeL: { extension: -8 }, toeR: { extension: -8 } } },
  channels: [
    ...rootPositionChannels,
    ...localRollChannels,
    ...spineChannels.lumbar.swing,
    ...spineChannels.thorax.swing,
    ...spineChannels.neck.swing,
    ...sideChannels.L.fullArm,
    ...sideChannels.L.fullLeg,
    ...sideChannels.R.fullArm,
    ...sideChannels.R.fullLeg,
  ],
  matrix,
});
