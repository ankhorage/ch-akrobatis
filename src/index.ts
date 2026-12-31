export { humanoidRig } from './features/rig/humanoid.ts';
export { defineRig } from './features/rig/topology.ts';
export { constrainAngles, channels, jointRotation } from './features/rig/constraints.ts';
export { constrainPose, evaluatePose, placeMarker } from './features/rig/kinematics.ts';
export {
  axisAngle,
  multiply,
  rotate,
  normalize,
  compose,
  IDENTITY,
  ZERO,
  X,
  Y,
  Z,
  add,
  sub,
  scale,
  length,
  dot,
  cross,
} from './features/rig/math.ts';
export type { Vec3, Quaternion, Transform } from './features/rig/math.ts';
export type {
  Channel,
  JointConstraint,
  JointDefinition,
  MarkerDefinition,
  RigDefinition,
  JointAngles,
  Pose,
  ConstrainedPose,
  LimitAdjustment,
  PoseResult,
} from './types/rig.ts';
export { solveIK } from './features/rig/ik.ts';
export type { IKTarget, IKOptions, IKResult } from './features/rig/ik.ts';
export { defineMotion, sampleMotion, evaluateMotion } from './features/motion/motion.ts';
export type {
  MotionChannel,
  MotionContact,
  MotionDefinition,
  MotionClip,
  MotionSample,
  MotionResult,
} from './features/motion/motion.ts';
export {
  headspin,
  nineteenNinety,
  flare,
  airflare,
  twoThousand,
  backspinOpen,
  backspinPack,
  headspinBall,
  headspinPencil,
  windmill,
  referenceMoves,
} from './features/moves/index.ts';
