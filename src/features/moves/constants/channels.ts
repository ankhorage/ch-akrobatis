import type { MotionChannel } from '../../motion/motion.ts';
import { X, Y, Z } from '../../rig/math.ts';

/** Ordered root coordinates shared by the rolling and aerial clips. */
export const rootPositionChannels: readonly MotionChannel[] = [
  { axis: 0, kind: 'rootPosition' },
  { axis: 1, kind: 'rootPosition' },
  { axis: 2, kind: 'rootPosition' },
];
export const localRollChannels: readonly MotionChannel[] = [
  { axis: Y, kind: 'rootRotation', space: 'local' },
  { axis: X, kind: 'rootRotation', space: 'local' },
  { axis: Y, kind: 'rootRotation', space: 'local' },
];
export const worldYawChannel: MotionChannel = { axis: Y, kind: 'rootRotation', space: 'world' };
export const aerialRotationChannels: readonly MotionChannel[] = [
  worldYawChannel,
  { axis: X, kind: 'rootRotation', space: 'world' },
  { axis: Z, kind: 'rootRotation', space: 'world' },
  worldYawChannel,
];

export const spineChannels = {
  lumbar: spineJointChannels('lumbar'),
  thorax: spineJointChannels('thorax'),
  neck: spineJointChannels('neck'),
};
export const sideChannels = {
  L: limbChannels('L'),
  R: limbChannels('R'),
};

/*** Build consecutive channels for the named rig joint in authored column order. */
function jointChannels(joint: string, ...names: string[]): MotionChannel[] {
  return names.map((channel) => ({ channel, joint, kind: 'joint' }));
}

/*** Provide spine swing coordinates and the optional axial twist. */
function spineJointChannels(joint: string) {
  const swing = jointChannels(joint, 'flexion', 'sideBend');
  return {
    swing,
    full: [...swing, ...jointChannels(joint, 'axialRotation')],
  };
}

/*** Define the named limb column groups symmetrically without changing their order. */
function limbChannels(side: 'L' | 'R') {
  const arm = [
    ...jointChannels(`shoulder${side}`, 'flexion', 'abduction', 'axialRotation'),
    ...jointChannels(`elbow${side}`, 'flexion'),
  ];
  const leg = [
    ...jointChannels(`hip${side}`, 'flexion', 'abduction', 'axialRotation'),
    ...jointChannels(`knee${side}`, 'flexion'),
  ];
  return {
    arm,
    fullArm: [
      ...jointChannels(`clavicle${side}`, 'elevation', 'protraction'),
      ...arm,
      ...jointChannels(`forearm${side}`, 'pronation'),
      ...jointChannels(`wrist${side}`, 'flexion', 'deviation'),
    ],
    leg,
    fullLeg: [...leg, ...jointChannels(`ankle${side}`, 'dorsiflexion')],
  };
}
