export { humanoidRig } from './humanoid.ts';
export { defineRig } from './topology.ts';
export { constrainAngles, channels, jointRotation } from './constraints.ts';
export { constrainPose, evaluatePose, placeMarker } from './kinematics.ts';
export { axisAngle, multiply, rotate, normalize, compose, IDENTITY, ZERO, X,Y,Z, add,sub,scale,length,dot,cross } from './math.ts';
export type { Vec3,Quaternion,Transform } from './math.ts';
export type { Channel,JointConstraint,JointDefinition,MarkerDefinition,RigDefinition,JointAngles,Pose,ConstrainedPose,LimitAdjustment,PoseResult } from './types.ts';
