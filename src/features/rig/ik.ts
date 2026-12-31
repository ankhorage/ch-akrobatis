import type { IKOptions, IKResult, IKTarget } from '../../types/ik.ts';
import type { Pose, PoseResult, RigDefinition } from '../../types/rig.ts';

import { moved, position, seedHinges, selectCoordinates } from './ik-coordinates.ts';
import type { Coordinate } from './ik-coordinates.ts';
import { improvePose, objective } from './ik-step.ts';
import { evaluatePose } from './kinematics.ts';
import { add, finite, length, readAt, scale, sub } from './math.ts';
import type { Vec3 } from './math.ts';
export type { IKOptions, IKResult, IKTarget } from '../../types/ik.ts';

/** Resolve and validate solver parameters. */
function validateOptions(options: IKOptions) {
  const tolerance = finite(options.tolerance ?? 0.0001, 'IK tolerance');
  const maxIterations = finite(options.maxIterations ?? 80, 'IK maxIterations');
  const damping = finite(options.damping ?? 0.025, 'IK damping');
  if (tolerance <= 0 || maxIterations < 0 || !Number.isInteger(maxIterations) || damping < 1e-8)
    throw new RangeError('invalid IK options');
  return { tolerance, maxIterations, damping };
}

/** Exact least-squares translation for a locked pose. */
function translatePose(
  rig: RigDefinition,
  current: PoseResult,
  targets: readonly IKTarget[],
): PoseResult {
  const total = targets.reduce((s, t) => s + (t.weight ?? 1), 0);
  const delta = targets.reduce<Vec3>(
    (s, t) => add(s, scale(sub(t.target, position(current, t)), (t.weight ?? 1) / total)),
    [0, 0, 0],
  );
  return evaluatePose(rig, {
    ...current.pose,
    root: { ...current.pose.root, position: add(current.pose.root.position, delta) },
  });
}

/** Run the bounded projected iteration, retaining the best feasible pose. */
function iterate(
  rig: RigDefinition,
  initial: PoseResult,
  coords: readonly Coordinate[],
  seed: number[],
  error: (r: PoseResult) => number[],
  reached: (r: PoseResult) => boolean,
  maxIterations: number,
  damping: number,
) {
  let current = initial;
  let iterations = 0;
  let bestPose = current;
  let bestCost = objective(error(current));
  if (seed.some((v) => v !== 0)) {
    current = evaluatePose(rig, moved(current.pose, coords, seed));
    const cost = objective(error(current));
    if (cost < bestCost) {
      bestCost = cost;
      bestPose = current;
    }
  }
  while (iterations < maxIterations && !reached(current)) {
    iterations++;
    const { next, best } = improvePose(rig, current, coords, error, damping);
    if (!next) break;
    current = next;
    if (best < bestCost) {
      bestCost = best;
      bestPose = current;
    }
  }
  if (!reached(current)) current = bestPose;
  return { current, iterations };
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
  const { tolerance, maxIterations, damping } = validateOptions(options);
  const { coords, jointMap, markerMap } = selectCoordinates(rig, targets, options);
  const weights = targets.map((t) => Math.sqrt(t.weight ?? 1));
  const error = (r: PoseResult) =>
    targets.flatMap((t, i) => scale(sub(t.target, position(r, t)), readAt(weights, i)));
  const reached = (r: PoseResult) =>
    targets.every((t) => length(sub(t.target, position(r, t))) <= tolerance);
  let current = evaluatePose(rig, input),
    iterations = 0;
  const { adjustments } = current;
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
    current = translatePose(rig, current, targets);
    iterations = 1;
    return finish();
  }
  const seed = seedHinges(current, targets, coords, jointMap, markerMap);
  ({ current, iterations } = iterate(
    rig,
    current,
    coords,
    seed,
    error,
    reached,
    maxIterations,
    damping,
  ));
  return finish();
}
