import type { Quaternion, Transform, Vec3 } from '../features/rig/math.ts';

/** A named, signed rotation coordinate about a local unit axis, in degrees. */
export type Channel = Readonly<{
  axis: Vec3;
  max: number;
  min: number;
  name: string;
}>;
type FixedConstraint = Readonly<{ kind: 'fixed' }>;
type AxialConstraint = Readonly<{ channel: Channel; kind: 'hinge' | 'twist' }>;
type UniversalConstraint = Readonly<{
  kind: 'universal';
  swing: readonly [Channel, Channel];
}>;
type BallConstraint = Readonly<{
  kind: 'ball';
  swing: readonly [Channel, Channel];
  twist: Channel;
}>;
export type JointConstraint =
  AxialConstraint | BallConstraint | FixedConstraint | UniversalConstraint;
export type JointDefinition = Readonly<{
  constraint: JointConstraint;
  id: string;
  offset: Vec3;
  parent: null | string;
  restRotation?: Quaternion;
}>;
export type MarkerDefinition = Readonly<{
  id: string;
  joint: string;
  offset: Vec3;
}>;
export type RigDefinition = Readonly<{
  id: string;
  joints: readonly JointDefinition[];
  markers: readonly MarkerDefinition[];
  root: string;
}>;
export type JointAngles = Readonly<Record<string, number>>;
export type Pose = Readonly<{
  joints?: Readonly<Record<string, JointAngles>>;
  root?: Readonly<{ position?: Vec3; rotation?: Quaternion }>;
}>;
export type ConstrainedPose = Readonly<{
  joints: Readonly<Record<string, JointAngles>>;
  root: Transform;
}>;
export type LimitAdjustment = Readonly<{
  applied: number;
  channel: string;
  joint: string;
  requested: number;
}>;
export type PoseResult = Readonly<{
  adjustments: readonly LimitAdjustment[];
  joints: Readonly<Record<string, Transform>>;
  markers: Readonly<Record<string, Vec3>>;
  pose: ConstrainedPose;
}>;
