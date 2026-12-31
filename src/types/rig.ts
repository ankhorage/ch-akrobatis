import type { Vec3, Quaternion, Transform } from '../features/rig/math.ts';

/** A named, signed rotation coordinate about a local unit axis, in degrees. */
export type Channel = Readonly<{
  name: string;
  axis: Vec3;
  min: number;
  max: number;
}>;
type FixedConstraint = Readonly<{ kind: 'fixed' }>;
type AxialConstraint = Readonly<{ kind: 'hinge' | 'twist'; channel: Channel }>;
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
  FixedConstraint | AxialConstraint | UniversalConstraint | BallConstraint;
export type JointDefinition = Readonly<{
  id: string;
  parent: string | null;
  offset: Vec3;
  restRotation?: Quaternion;
  constraint: JointConstraint;
}>;
export type MarkerDefinition = Readonly<{
  id: string;
  joint: string;
  offset: Vec3;
}>;
export type RigDefinition = Readonly<{
  id: string;
  root: string;
  joints: readonly JointDefinition[];
  markers: readonly MarkerDefinition[];
}>;
export type JointAngles = Readonly<Record<string, number>>;
export type Pose = Readonly<{
  root?: Readonly<{ position?: Vec3; rotation?: Quaternion }>;
  joints?: Readonly<Record<string, JointAngles>>;
}>;
export type ConstrainedPose = Readonly<{
  root: Transform;
  joints: Readonly<Record<string, JointAngles>>;
}>;
export type LimitAdjustment = Readonly<{
  joint: string;
  channel: string;
  requested: number;
  applied: number;
}>;
export type PoseResult = Readonly<{
  pose: ConstrainedPose;
  adjustments: readonly LimitAdjustment[];
  joints: Readonly<Record<string, Transform>>;
  markers: Readonly<Record<string, Vec3>>;
}>;
