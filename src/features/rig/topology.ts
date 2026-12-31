import { dot, normalize, unit, vector } from './math.ts';
import { channels } from './constraints.ts';
import type { Channel, JointDefinition, MarkerDefinition, RigDefinition } from '../../types/rig.ts';

function freeze<T>(value: T): T {
  if (value !== null && typeof value === 'object' && !Object.isFrozen(value)) {
    for (const v of Object.values(value)) freeze(v);
    Object.freeze(value);
  }
  return value;
}
function checkChannel(c: Channel): void {
  if (
    !c.name ||
    !Number.isFinite(c.min) ||
    !Number.isFinite(c.max) ||
    c.min > 0 ||
    c.max < 0 ||
    c.min > c.max
  )
    throw new RangeError('invalid channel range: ' + c.name);
  const a = unit(c.axis);
  if (Math.abs(dot(a, c.axis) - 1) > 1e-8)
    throw new RangeError('channel axis must be unit length: ' + c.name);
}
/** Copy, validate and topologically order a rig; the returned graph is immutable.
 * Rest offsets and rotations define the local frame relative to each parent. */
export function defineRig(
  id: string,
  joints: readonly JointDefinition[],
  markers: readonly MarkerDefinition[],
): RigDefinition {
  if (!id) throw new TypeError('rig id is required');
  const jointMap = new Map<string, JointDefinition>();
  for (const input of joints) {
    if (!input.id || jointMap.has(input.id))
      throw new TypeError('duplicate or empty joint id: ' + input.id);
    vector(input.offset, 'joint offset');
    if (input.restRotation) normalize(input.restRotation);
    const cs = channels(input.constraint);
    if (new Set(cs.map((c) => c.name)).size !== cs.length)
      throw new TypeError('duplicate channel name: ' + input.id);
    cs.forEach(checkChannel);
    if (input.constraint.kind === 'ball' || input.constraint.kind === 'universal') {
      for (let i = 0; i < cs.length; i++)
        for (let j = i + 1; j < cs.length; j++)
          if (Math.abs(dot(cs[i].axis, cs[j].axis)) > 1e-8)
            throw new TypeError('joint axes must be orthogonal: ' + input.id);
      // Swing beyond a half-turn has ambiguous directions in exponential coordinates.
      for (const c of input.constraint.swing)
        if (c.min < -180 || c.max > 180)
          throw new RangeError('swing range exceeds 180 degrees: ' + input.id);
    }
    jointMap.set(input.id, input);
  }
  const roots = joints.filter((j) => j.parent === null);
  if (roots.length !== 1) throw new TypeError('rig must have exactly one root');
  if (
    roots[0].constraint.kind !== 'fixed' ||
    roots[0].offset.some((n) => n !== 0) ||
    roots[0].restRotation
  )
    throw new TypeError('root uses only the pose root transform');
  const order: JointDefinition[] = [],
    visiting = new Set<string>(),
    done = new Set<string>();
  function visit(j: JointDefinition) {
    if (visiting.has(j.id)) throw new TypeError('joint cycle: ' + j.id);
    if (done.has(j.id)) return;
    visiting.add(j.id);
    if (j.parent !== null) {
      const p = jointMap.get(j.parent);
      if (!p) throw new TypeError('unknown parent: ' + j.parent);
      visit(p);
    }
    visiting.delete(j.id);
    done.add(j.id);
    order.push(j);
  }
  for (const j of joints) visit(j);
  const markerIds = new Set<string>();
  for (const m of markers) {
    if (!m.id || markerIds.has(m.id)) throw new TypeError('duplicate or empty marker id: ' + m.id);
    if (!jointMap.has(m.joint)) throw new TypeError('unknown marker joint: ' + m.joint);
    vector(m.offset, 'marker offset');
    markerIds.add(m.id);
  }
  // Clone only JSON-like domain data to keep caller objects mutable and avoid platform APIs.
  return freeze(
    JSON.parse(JSON.stringify({ id, root: roots[0].id, joints: order, markers })) as RigDefinition,
  );
}
