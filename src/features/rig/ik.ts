import { channels } from './constraints.ts';
import { evaluatePose } from './kinematics.ts';
import { add, finite, length, scale, sub, vector } from './math.ts';
import type { Vec3 } from './math.ts';
import type { ConstrainedPose, Pose, PoseResult, RigDefinition } from '../../types/rig.ts';

export type IKTarget = Readonly<
  ({ marker: string; joint?: never } | { joint: string; marker?: never }) & {
    target: Vec3;
    weight?: number;
  }
>;
export type IKOptions = Readonly<{
  /** Allowed actuated joints; omitted selects target ancestors, [] locks all. */
  joints?: readonly string[];
  allowRootTranslation?: boolean;
  tolerance?: number;
  maxIterations?: number;
  damping?: number;
}>;
export type IKResult = Readonly<{
  result: PoseResult;
  converged: boolean;
  iterations: number;
  residuals: readonly Readonly<{ target: IKTarget; position: Vec3; distance: number }>[];
}>;
type Coordinate = { joint: string; channel: string } | { axis: 0 | 1 | 2 };
const DEG = 180 / Math.PI;
const position = (r: PoseResult, t: IKTarget): Vec3 =>
  t.marker !== undefined ? r.markers[t.marker] : r.joints[t.joint].position;

function moved(
  p: ConstrainedPose,
  coordinates: readonly Coordinate[],
  delta: readonly number[],
): Pose {
  const root = [...p.root.position] as [number, number, number];
  const joints = { ...p.joints };
  for (let k = 0; k < coordinates.length; k++) {
    const c = coordinates[k];
    if ('axis' in c) root[c.axis] += delta[k];
    else
      joints[c.joint] = {
        ...joints[c.joint],
        [c.channel]: p.joints[c.joint][c.channel] + delta[k] * DEG,
      };
  }
  return { root: { ...p.root, position: root }, joints };
}

/** Solve a small positive definite damped task-space system by elimination. */
function solve(a: number[][], b: number[]): number[] {
  const m = a.map((row, i) => [...row, b[i]]);
  for (let k = 0; k < b.length; k++) {
    for (let i = k + 1; i < b.length; i++) {
      const f = m[i][k] / m[k][k];
      for (let j = k + 1; j <= b.length; j++) m[i][j] -= f * m[k][j];
    }
  }
  const x = Array<number>(b.length).fill(0);
  for (let i = b.length - 1; i >= 0; i--) {
    let v = m[i][b.length];
    for (let j = i + 1; j < b.length; j++) v -= m[i][j] * x[j];
    x[i] = v / m[i][i];
  }
  return x;
}

/** Constrained position IK via damped least squares and projected FK.
 * Root orientation is authored, never changed by IK. Angles and bone lengths
 * always obey the rig; inconsistent targets yield explicit residuals. */
export function solveIK(
  rig: RigDefinition,
  input: Pose,
  targets: readonly IKTarget[],
  options: IKOptions = {},
): IKResult {
  if (!targets.length) throw new RangeError('IK requires at least one target');
  const tolerance = finite(options.tolerance ?? 0.0001, 'IK tolerance');
  const maxIterations = finite(options.maxIterations ?? 80, 'IK maxIterations');
  const damping = finite(options.damping ?? 0.025, 'IK damping');
  if (tolerance <= 0 || maxIterations < 0 || !Number.isInteger(maxIterations) || damping < 1e-8)
    throw new RangeError('invalid IK options');
  const jointMap = new Map(rig.joints.map((j) => [j.id, j]));
  const markerMap = new Map(rig.markers.map((m) => [m.id, m]));
  const ancestors = new Set<string>();
  for (const t of targets) {
    vector(t.target, 'IK target');
    if (finite(t.weight ?? 1, 'IK weight') <= 0) throw new RangeError('IK weight must be positive');
    const marker = t.marker !== undefined ? markerMap.get(t.marker) : undefined;
    if (t.marker !== undefined && !marker) throw new RangeError('unknown IK marker: ' + t.marker);
    let j = jointMap.get(marker?.joint ?? t.joint!);
    if (!j) throw new RangeError('unknown IK joint: ' + t.joint);
    // Rotation of a joint cannot translate its own origin.
    if (t.marker === undefined) j = j.parent === null ? undefined : jointMap.get(j.parent);
    while (j) {
      ancestors.add(j.id);
      j = j.parent === null ? undefined : jointMap.get(j.parent);
    }
  }
  const allowed = options.joints ? new Set(options.joints) : ancestors;
  for (const id of allowed) if (!jointMap.has(id)) throw new RangeError('unknown IK joint: ' + id);
  const coords: Coordinate[] = [];
  for (const j of rig.joints)
    if (allowed.has(j.id) && ancestors.has(j.id)) {
      for (const c of channels(j.constraint))
        if (c.min !== c.max) coords.push({ joint: j.id, channel: c.name });
    }
  if (options.allowRootTranslation) coords.push({ axis: 0 }, { axis: 1 }, { axis: 2 });
  const weights = targets.map((t) => Math.sqrt(t.weight ?? 1));
  const error = (r: PoseResult) =>
    targets.flatMap((t, i) => scale(sub(t.target, position(r, t)), weights[i]));
  const objective = (e: number[]) => e.reduce((s, v) => s + v * v, 0);
  const reached = (r: PoseResult) =>
    targets.every((t) => length(sub(t.target, position(r, t))) <= tolerance);
  let current = evaluatePose(rig, input),
    iterations = 0;
  const adjustments = current.adjustments;
  function finish(): IKResult {
    const residuals = targets.map((t) => ({
      target: t,
      position: position(current, t),
      distance: length(sub(t.target, position(current, t))),
    }));
    return {
      result: { ...current, adjustments },
      converged: residuals.every((r) => r.distance <= tolerance),
      iterations,
      residuals,
    };
  }
  if (reached(current) || !coords.length || maxIterations === 0) return finish();
  if (coords.every((c) => 'axis' in c)) {
    // Exact least-squares translation for a locked pose (including one contact).
    const total = targets.reduce((s, t) => s + (t.weight ?? 1), 0);
    const delta = targets.reduce<Vec3>(
      (s, t) => add(s, scale(sub(t.target, position(current, t)), (t.weight ?? 1) / total)),
      [0, 0, 0],
    );
    current = evaluatePose(rig, {
      ...current.pose,
      root: { ...current.pose.root, position: add(current.pose.root.position, delta) },
    });
    iterations = 1;
    return finish();
  }
  // At the straight end of a one-sided hinge, a shortening target can
  // favor the wrong bend direction in the first-order Jacobian. Seed an
  // inward bend only when a downstream target is closer to that joint's
  // parent than the current effector. Preserve the best feasible pose.
  let bestPose = current;
  let bestCost = objective(error(current));
  const seed = coords.map((c) => {
    if (!('joint' in c)) return 0;
    const joint = jointMap.get(c.joint)!;
    if (joint.constraint.kind !== 'hinge' || joint.parent === null) return 0;
    const ch = joint.constraint.channel,
      angle = current.pose.joints[c.joint][c.channel];
    const direction = ch.min === 0 && angle === 0 ? 1 : ch.max === 0 && angle === 0 ? -1 : 0;
    if (!direction) return 0;
    const pivot = current.joints[joint.parent].position;
    const shortens = targets.some((t) => {
      let id = t.marker !== undefined ? markerMap.get(t.marker)!.joint : t.joint;
      while (id !== c.joint) {
        const parent = jointMap.get(id)!.parent;
        if (parent === null) return false;
        id = parent;
      }
      return length(sub(t.target, pivot)) < length(sub(position(current, t), pivot)) - 0.001;
    });
    return shortens
      ? direction * Math.min(0.35, Math.max(Math.abs(ch.min), Math.abs(ch.max)) / DEG)
      : 0;
  });
  if (seed.some((v) => v !== 0)) {
    current = evaluatePose(rig, moved(current.pose, coords, seed));
    const cost = objective(error(current));
    if (cost < bestCost) {
      bestCost = cost;
      bestPose = current;
    }
  }
  const h = 0.0001;
  while (iterations < maxIterations && !reached(current)) {
    iterations++;
    const e = error(current),
      baseline = objective(e);
    const derivatives = coords.map((_, k) => {
      const delta = coords.map((__, i) => (i === k ? h : 0));
      const plus = evaluatePose(rig, moved(current.pose, coords, delta));
      const minus = evaluatePose(
        rig,
        moved(
          current.pose,
          coords,
          delta.map((v) => -v),
        ),
      );
      const a = error(plus),
        b = error(minus);
      return {
        central: a.map((v, i) => (b[i] - v) / (2 * h)),
        positive: a.map((v, i) => (e[i] - v) / h),
        negative: b.map((v, i) => (v - e[i]) / h),
      };
    });
    let columns = derivatives.map((d) => d.central);
    const norm = (v: number[]) => v.reduce((s, n) => s + n * n, 0);
    const inner = (a: number[], b: number[]) => a.reduce((s, v, i) => s + v * b[i], 0);
    const calculate = () => {
      const system = e.map((_, i) =>
        e.map((__, j) =>
          columns.reduce((s, c) => s + c[i] * c[j], i === j ? damping * damping : 0),
        ),
      );
      const task = solve(system, e);
      return columns.map((c) => inner(c, task));
    };
    let step = calculate();
    // A joint at a hard stop has only an inward derivative. Redistribute
    // outward requests to free coordinates rather than repeatedly clipping.
    const blocked = new Set<number>();
    for (let pass = 0; pass < coords.length; pass++) {
      let changed = false;
      for (let i = 0; i < coords.length; i++) {
        if (blocked.has(i)) continue;
        const d = derivatives[i],
          direction = step[i] >= 0 ? d.positive : d.negative;
        if (norm(direction) < 1e-14 && norm(d.central) > 1e-14) {
          blocked.add(i);
          changed = true;
        }
      }
      if (!changed) break;
      columns = columns.map((c, i) => (blocked.has(i) ? c.map(() => 0) : c));
      step = calculate();
    }
    const cap = Math.max(
      1,
      ...step.map((v, i) => Math.abs(v) / ('axis' in coords[i] ? 0.25 : 0.35)),
    );
    let next: PoseResult | undefined;
    let best = baseline;
    function tryStep(delta: number[]) {
      const candidate = evaluatePose(rig, moved(current.pose, coords, delta));
      const cost = objective(error(candidate));
      if (cost < best - 1e-16) {
        best = cost;
        next = candidate;
      }
    }
    for (let f = 1 / cap; f >= 1 / (cap * 64); f /= 2) {
      tryStep(step.map((v) => v * f));
      if (next) break;
    }
    // A straight chain can be singular in the direction of shortening.
    // Try bounded deterministic bends only when the linear step stalls.
    if (!next) {
      for (let k = 0; k < coords.length; k++)
        if ('joint' in coords[k]) {
          for (const angle of [-0.15, 0.15, -0.05, 0.05]) {
            tryStep(coords.map((_, i) => (i === k ? angle : 0)));
          }
        }
    }
    if (!next) {
      // Bend a pair in an approximate Jacobian null direction. This
      // escapes the straight-chain singularity without moving away from
      // the target to first order.
      for (let i = 0; i < coords.length; i++)
        if ('joint' in coords[i]) {
          for (let j = i + 1; j < coords.length; j++)
            if ('joint' in coords[j]) {
              const ci = derivatives[i].central,
                cj = derivatives[j].central;
              const ni = norm(ci),
                nj = norm(cj),
                d = inner(ci, cj);
              if (ni < 1e-12 || nj < 1e-12 || d * d < 0.95 * ni * nj) continue;
              const ratio = -d / nj;
              for (const sign of [-1, 1]) {
                const bend = (sign * 0.2) / Math.max(1, Math.abs(ratio));
                tryStep(coords.map((_, k) => (k === i ? bend : k === j ? bend * ratio : 0)));
              }
            }
        }
    }
    if (!next) break;
    current = next;
    if (best < bestCost) {
      bestCost = best;
      bestPose = current;
    }
  }
  if (!reached(current)) current = bestPose;
  return finish();
}
