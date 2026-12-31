import type {
  ConstrainedPose,
  JointAngles,
  LimitAdjustment,
  Pose,
  PoseResult,
  RigDefinition,
} from '../../types/rig.ts';

import { channels, constrainAngles, jointRotation } from './constraints.ts';
import { add, compose, IDENTITY, multiply, normalize, rotate, sub, vector, ZERO } from './math.ts';
import type { Transform, Vec3 } from './math.ts';

/** Invalid inputs fail explicitly; valid out-of-range angles are projected
 * into the allowed region and every changed channel is reported. */
export function constrainPose(
  rig: RigDefinition,
  input: Pose = {},
): { adjustments: readonly LimitAdjustment[]; pose: ConstrainedPose } {
  const known = new Set(rig.joints.map((j) => j.id));
  for (const key of Object.keys(input.joints ?? {}))
    if (!known.has(key)) throw new RangeError('unknown joint: ' + key);
  const values = Object.create(null) as Record<string, JointAngles>;
  const adjustments: LimitAdjustment[] = [];
  for (const j of rig.joints) {
    const requested = input.joints?.[j.id] ?? {};
    const applied = constrainAngles(j.constraint, requested);
    values[j.id] = applied;
    for (const c of channels(j.constraint)) {
      const old = requested[c.name] ?? 0,
        next = applied[c.name];
      if (Math.abs(old - next) > 1e-9)
        adjustments.push({ joint: j.id, channel: c.name, requested: old, applied: next });
    }
  }
  return {
    pose: {
      root: {
        position: vector(input.root?.position ?? ZERO, 'root position'),
        rotation: normalize(input.root?.rotation ?? IDENTITY),
      },
      joints: values,
    },
    adjustments,
  };
}
/** Forward kinematics. All joint/marker positions are world-space; relative
 * bone lengths are invariant. No dependencies on graphics, clock or platform. */
export function evaluatePose(rig: RigDefinition, input: Pose = {}): PoseResult {
  const { pose, adjustments } = constrainPose(rig, input);
  const world = Object.create(null) as Record<string, Transform>;
  for (const j of rig.joints) {
    if (j.parent === null) {
      world[j.id] = pose.root;
      continue;
    }
    const localRotation = multiply(
      j.restRotation ?? IDENTITY,
      jointRotation(j.constraint, pose.joints[j.id]),
    );
    world[j.id] = compose(world[j.parent], { position: j.offset, rotation: localRotation });
  }
  const markers = Object.create(null) as Record<string, Vec3>;
  for (const m of rig.markers) {
    const t = world[m.joint];
    markers[m.id] = add(t.position, rotate(t.rotation, m.offset));
  }
  return { pose, adjustments, joints: world, markers };
}
/** Translate the root to place one marker at a target. This is exact contact
 * placement by translation, not IK or collision/force solving. */
export function placeMarker(
  rig: RigDefinition,
  input: Pose,
  marker: string,
  target: Vec3,
): ConstrainedPose {
  const result = evaluatePose(rig, input);
  const entry = Object.entries(result.markers).find(([id]) => id === marker);
  if (!entry) throw new RangeError('unknown marker: ' + marker);
  const [, p] = entry;
  return {
    root: {
      ...result.pose.root,
      position: add(result.pose.root.position, sub(vector(target, 'marker target'), p)),
    },
    joints: result.pose.joints,
  };
}
