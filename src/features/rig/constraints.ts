import type { Channel, JointAngles, JointConstraint } from '../../types/rig.ts';

import { add, axisAngle, finite, IDENTITY, multiply, rotationVector, scale } from './math.ts';
import type { Quaternion } from './math.ts';

export function channels(constraint: JointConstraint): readonly Channel[] {
  switch (constraint.kind) {
    case 'fixed':
      return [];
    case 'hinge':
    case 'twist':
      return [constraint.channel];
    case 'universal':
      return constraint.swing;
    case 'ball':
      return [...constraint.swing, constraint.twist];
  }
}
const clamp = (value: number, lo: number, hi: number): number => Math.max(lo, Math.min(hi, value));

/** Swing coordinates form one rotation vector. Their asymmetric ellipse avoids
 * simultaneous extremes that would be allowed by independent Euler clamps. */
export function constrainAngles(constraint: JointConstraint, input: JointAngles = {}): JointAngles {
  const cs = channels(constraint),
    names = new Set(cs.map((c) => c.name));
  for (const name of Object.keys(input))
    if (!names.has(name)) throw new RangeError('unknown joint channel: ' + name);
  const values: Record<string, number> = Object.fromEntries(
    cs.map((c) => [
      c.name,
      clamp(finite(Object.hasOwn(input, c.name) ? input[c.name] : 0, c.name), c.min, c.max),
    ]),
  );
  if (constraint.kind === 'ball' || constraint.kind === 'universal') {
    const [a, b] = constraint.swing;
    const u = values[a.name],
      v = values[b.name];
    const aMax = u >= 0 ? a.max : -a.min,
      bMax = v >= 0 ? b.max : -b.min;
    const norm = Math.hypot(aMax ? u / aMax : 0, bMax ? v / bMax : 0);
    if (norm > 1) {
      values[a.name] = u / norm;
      values[b.name] = v / norm;
    }
  }
  return values;
}
/** Twist acts about the rest axis before swing, and cannot redirect the
 * longitudinal bone axis. All rotations are relative to the joint rest frame. */
export function jointRotation(
  constraint: JointConstraint,
  requested: JointAngles = {},
): Quaternion {
  const a = constrainAngles(constraint, requested);
  switch (constraint.kind) {
    case 'fixed':
      return IDENTITY;
    case 'hinge':
    case 'twist':
      return axisAngle(constraint.channel.axis, a[constraint.channel.name]);
    case 'universal':
    case 'ball': {
      const [x, y] = constraint.swing;
      const swing = rotationVector(add(scale(x.axis, a[x.name]), scale(y.axis, a[y.name])));
      return constraint.kind === 'ball'
        ? multiply(swing, axisAngle(constraint.twist.axis, a[constraint.twist.name]))
        : swing;
    }
  }
}
