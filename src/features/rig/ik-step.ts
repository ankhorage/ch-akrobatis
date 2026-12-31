import type { PoseResult, RigDefinition } from '../../types/rig.ts';

import { moved } from './ik-coordinates.ts';
import type { Coordinate } from './ik-coordinates.ts';
import { evaluatePose } from './kinematics.ts';
import { readAt } from './math.ts';

interface Derivative {
  central: number[];
  negative: number[];
  positive: number[];
}
type ErrorVector = (pose: PoseResult) => number[];
/** Euclidean squared norm. */
export const objective = (v: number[]) => v.reduce((s, n) => s + n * n, 0);
const norm = objective;
const inner = (a: number[], b: number[]) => a.reduce((s, v, i) => s + v * readAt(b, i), 0);

/** Solve a small positive definite damped task-space system by elimination. */
function solve(a: number[][], b: number[]): number[] {
  const m = a.map((row, i) => [...row, readAt(b, i)]);
  for (let k = 0; k < b.length; k++) {
    const pivot = readAt(m, k);
    const diagonal = readAt(pivot, k);
    for (let i = k + 1; i < b.length; i++) {
      const row = readAt(m, i);
      const f = readAt(row, k) / diagonal;
      m.splice(
        i,
        1,
        row.map((v, j) => (j > k ? v - f * readAt(pivot, j) : v)),
      );
    }
  }
  const x = Array<number>(b.length).fill(0);
  for (let i = b.length - 1; i >= 0; i--) {
    const row = readAt(m, i);
    let v = readAt(row, b.length);
    for (let j = i + 1; j < b.length; j++) v -= readAt(row, j) * readAt(x, j);
    x.splice(i, 1, v / readAt(row, i));
  }
  return x;
}

/** Evaluate central and one-sided finite differences. */
function differentiate(
  rig: RigDefinition,
  current: PoseResult,
  coords: readonly Coordinate[],
  error: ErrorVector,
  e: number[],
): Derivative[] {
  const h = 0.0001;
  return coords.map((_, k) => {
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
      central: a.map((v, i) => (readAt(b, i) - v) / (2 * h)),
      positive: a.map((v, i) => (readAt(e, i) - v) / h),
      negative: b.map((v, i) => (v - readAt(e, i)) / h),
    };
  });
}

/** Redistribute blocked outward hinge requests to available coordinates. */
function calculateStep(derivatives: Derivative[], e: number[], damping: number): number[] {
  let columns = derivatives.map((d) => d.central);
  const calculate = () => {
    const system = e.map((_, i) =>
      e.map((__, j) =>
        columns.reduce((s, c) => s + readAt(c, i) * readAt(c, j), i === j ? damping * damping : 0),
      ),
    );
    const task = solve(system, e);
    return columns.map((c) => inner(c, task));
  };
  let step = calculate();
  // A joint at a hard stop has only an inward derivative. Redistribute
  // outward requests to free coordinates rather than repeatedly clipping.
  const blocked = new Set<number>();
  for (const _ of derivatives) {
    let changed = false;
    for (const [i, d] of derivatives.entries()) {
      if (blocked.has(i)) continue;
      const direction = readAt(step, i) >= 0 ? d.positive : d.negative;
      if (norm(direction) < 1e-14 && norm(d.central) > 1e-14) {
        blocked.add(i);
        changed = true;
      }
    }
    if (!changed) break;
    columns = columns.map((c, i) => (blocked.has(i) ? c.map(() => 0) : c));
    step = calculate();
  }
  return step;
}

/** Try bounded pair bends along approximate Jacobian null directions. */
function tryPairedBends(
  coords: readonly Coordinate[],
  derivatives: Derivative[],
  tryStep: (delta: number[]) => void,
): void {
  for (let i = 0; i < coords.length; i++)
    if ('joint' in readAt(coords, i)) {
      for (let j = i + 1; j < coords.length; j++)
        if ('joint' in readAt(coords, j)) {
          const ci = readAt(derivatives, i).central,
            cj = readAt(derivatives, j).central;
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

/** Select the lowest-cost feasible increment, with bounded singularity recovery. */
export function improvePose(
  rig: RigDefinition,
  current: PoseResult,
  coords: readonly Coordinate[],
  error: ErrorVector,
  damping: number,
): { best: number; next: PoseResult | undefined } {
  const e = error(current);
  const baseline = objective(e);
  const derivatives = differentiate(rig, current, coords, error, e);
  const step = calculateStep(derivatives, e, damping);
  const cap = Math.max(
    1,
    ...step.map((v, i) => Math.abs(v) / ('axis' in readAt(coords, i) ? 0.25 : 0.35)),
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
    for (const [k, coordinate] of coords.entries())
      if ('joint' in coordinate) {
        for (const angle of [-0.15, 0.15, -0.05, 0.05]) {
          tryStep(coords.map((_, i) => (i === k ? angle : 0)));
        }
      }
  }
  if (!next) tryPairedBends(coords, derivatives, tryStep);
  return { next, best };
}
