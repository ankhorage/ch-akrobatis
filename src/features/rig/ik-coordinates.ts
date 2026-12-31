import type { IKOptions, IKTarget } from '../../types/ik.ts';
import type {
  ConstrainedPose,
  JointDefinition,
  MarkerDefinition,
  Pose,
  PoseResult,
  RigDefinition,
} from '../../types/rig.ts';

import { channels } from './constraints.ts';
import { finite, length, readAt, sub, vector } from './math.ts';
import type { Vec3 } from './math.ts';

export type Coordinate = { axis: 0 | 1 | 2 } | { channel: string; joint: string };
const DEG = 180 / Math.PI;

/** Resolve the position of a validated target. */
export const position = (r: PoseResult, t: IKTarget): Vec3 =>
  t.marker !== undefined ? r.markers[t.marker] : r.joints[t.joint].position;

/** Apply a candidate increment to the constrained pose. */
export function moved(
  p: ConstrainedPose,
  coordinates: readonly Coordinate[],
  delta: readonly number[],
): Pose {
  const root = [...p.root.position] as [number, number, number];
  const joints = { ...p.joints };
  for (const [k, c] of coordinates.entries()) {
    if ('axis' in c) root[c.axis] += readAt(delta, k);
    else
      joints[c.joint] = {
        ...joints[c.joint],
        [c.channel]: p.joints[c.joint][c.channel] + readAt(delta, k) * DEG,
      };
  }
  return { root: { ...p.root, position: root }, joints };
}

/** Collect the movable ancestors of validated targets. */
function collectAncestors(
  targets: readonly IKTarget[],
  jointMap: ReadonlyMap<string, JointDefinition>,
  markerMap: ReadonlyMap<string, MarkerDefinition>,
): Set<string> {
  const ancestors = new Set<string>();
  for (const t of targets) {
    vector(t.target, 'IK target');
    if (finite(t.weight ?? 1, 'IK weight') <= 0) throw new RangeError('IK weight must be positive');
    const marker = t.marker !== undefined ? markerMap.get(t.marker) : undefined;
    if (t.marker !== undefined && !marker) throw new RangeError('unknown IK marker: ' + t.marker);
    const jointId = marker?.joint ?? t.joint;
    let j = jointId === undefined ? undefined : jointMap.get(jointId);
    if (!j) throw new RangeError('unknown IK joint: ' + t.joint);
    // Rotation of a joint cannot translate its own origin.
    if (t.marker === undefined) j = j.parent === null ? undefined : jointMap.get(j.parent);
    while (j) {
      ancestors.add(j.id);
      j = j.parent === null ? undefined : jointMap.get(j.parent);
    }
  }
  return ancestors;
}

/** Select the actuated ancestors of each target and validate the target data. */
export function selectCoordinates(
  rig: RigDefinition,
  targets: readonly IKTarget[],
  options: IKOptions,
) {
  const jointMap = new Map(rig.joints.map((j) => [j.id, j]));
  const markerMap = new Map(rig.markers.map((m) => [m.id, m]));
  const ancestors = collectAncestors(targets, jointMap, markerMap);
  const allowed = options.joints ? new Set(options.joints) : ancestors;
  for (const id of allowed) if (!jointMap.has(id)) throw new RangeError('unknown IK joint: ' + id);
  const coords: Coordinate[] = [];
  for (const j of rig.joints)
    if (allowed.has(j.id) && ancestors.has(j.id)) {
      for (const c of channels(j.constraint))
        if (c.min !== c.max) coords.push({ joint: j.id, channel: c.name });
    }
  if (options.allowRootTranslation) coords.push({ axis: 0 }, { axis: 1 }, { axis: 2 });
  return { coords, jointMap, markerMap };
}

/** Seed a one-sided hinge inward when a downstream target shortens the chain. */
export function seedHinges(
  current: PoseResult,
  targets: readonly IKTarget[],
  coords: readonly Coordinate[],
  jointMap: ReadonlyMap<string, JointDefinition>,
  markerMap: ReadonlyMap<string, MarkerDefinition>,
): number[] {
  return coords.map((c) => {
    if (!('joint' in c)) return 0;
    const joint = jointMap.get(c.joint);
    if (!joint) throw new RangeError('unknown IK joint: ' + c.joint);
    if (joint.constraint.kind !== 'hinge' || joint.parent === null) return 0;
    const ch = joint.constraint.channel,
      angle = current.pose.joints[c.joint][c.channel];
    const direction = ch.min === 0 && angle === 0 ? 1 : ch.max === 0 && angle === 0 ? -1 : 0;
    if (!direction) return 0;
    const pivot = current.joints[joint.parent].position;
    const shortens = targets.some((t) => {
      let id = t.marker !== undefined ? markerMap.get(t.marker)?.joint : t.joint;
      while (id !== c.joint) {
        const parent = id === undefined ? undefined : jointMap.get(id)?.parent;
        if (parent == null) return false;
        id = parent;
      }
      return length(sub(t.target, pivot)) < length(sub(position(current, t), pivot)) - 0.001;
    });
    return shortens
      ? direction * Math.min(0.35, Math.max(Math.abs(ch.min), Math.abs(ch.max)) / DEG)
      : 0;
  });
}
