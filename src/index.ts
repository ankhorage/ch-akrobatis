export { defineMotion, evaluateMotion, sampleMotion } from './features/motion/motion.ts';
export type {
  MotionChannel,
  MotionClip,
  MotionContact,
  MotionDefinition,
  MotionResult,
  MotionSample,
} from './features/motion/motion.ts';
export {
  airflare,
  backspinOpen,
  backspinPack,
  flare,
  headspin,
  headspinBall,
  headspinPencil,
  nineteenNinety,
  referenceMoves,
  twoThousand,
  windmill,
} from './features/moves/index.ts';
export { channels, constrainAngles, jointRotation } from './features/rig/constraints.ts';
export { humanoidRig } from './features/rig/humanoid.ts';
export { solveIK } from './features/rig/ik.ts';
export type { IKOptions, IKResult, IKTarget } from './features/rig/ik.ts';
export { constrainPose, evaluatePose, placeMarker } from './features/rig/kinematics.ts';
export {
  add,
  axisAngle,
  compose,
  cross,
  dot,
  IDENTITY,
  length,
  multiply,
  normalize,
  rotate,
  scale,
  sub,
  X,
  Y,
  Z,
  ZERO,
} from './features/rig/math.ts';
export type { Quaternion, Transform, Vec3 } from './features/rig/math.ts';
export { defineRig } from './features/rig/topology.ts';
export type {
  Channel,
  ConstrainedPose,
  JointAngles,
  JointConstraint,
  JointDefinition,
  LimitAdjustment,
  MarkerDefinition,
  Pose,
  PoseResult,
  RigDefinition,
} from './types/rig.ts';
