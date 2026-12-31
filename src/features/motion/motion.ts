import type { Pose, PoseResult, RigDefinition } from '../../types/rig.ts';
import { channels } from '../rig/constraints.ts';
import { solveIK } from '../rig/ik.ts';
import type { IKOptions, IKResult, IKTarget } from '../rig/ik.ts';
import { constrainPose, evaluatePose } from '../rig/kinematics.ts';
import { axisAngle, finite, multiply, readAt, unit, vector } from '../rig/math.ts';
import type { Vec3 } from '../rig/math.ts';

type Interpolation = 'linear' | 'step';
export type MotionChannel = Readonly<
  (
    | { axis: 0 | 1 | 2; kind: 'rootPosition' }
    | { axis: Vec3; kind: 'rootRotation'; space: 'local' | 'world' }
    | { channel: string; joint: string; kind: 'joint' }
  ) & { interpolation?: Interpolation }
>;
export type MotionContact = Readonly<{
  from: number;
  marker: string;
  target: Vec3;
  to: number;
  weight?: number;
}>;
export type MotionDefinition = Readonly<{
  channels: readonly MotionChannel[];
  id: string;
  loop: boolean;
  /** Each row is [seconds, ...channelValues]. Rotation channels are unwrapped degrees. */
  matrix: readonly (readonly number[])[];
  basePose?: Pose;
  contactIK?: IKOptions;
  contacts?: readonly MotionContact[];
}>;
export type MotionClip = MotionDefinition & Readonly<{ duration: number; rigId: string }>;
export type MotionSample = Readonly<{ contacts: readonly IKTarget[]; pose: Pose; time: number }>;
export type MotionResult = Readonly<{
  result: PoseResult;
  sample: MotionSample;
  ik?: IKResult;
}>;

function freeze<T>(v: T): T {
  if (v !== null && typeof v === 'object' && !Object.isFrozen(v)) {
    for (const child of Object.values(v)) freeze(child);
    Object.freeze(v);
  }
  return v;
}

/** Validate values even when a caller supplies untyped motion data. */
function assertOneOf(value: unknown, allowed: readonly unknown[], message: string): void {
  if (!allowed.includes(value)) throw new RangeError(message);
}

/** Validate channel identity, axes and column uniqueness. */
function validateChannels(rig: RigDefinition, motionChannels: readonly MotionChannel[]): void {
  const names = new Set<string>();
  for (const c of motionChannels) {
    assertOneOf(c.interpolation ?? 'linear', ['linear', 'step'], 'invalid interpolation');
    assertOneOf(c.kind, ['joint', 'rootPosition', 'rootRotation'], 'unknown motion channel kind');
    if (c.kind === 'joint') {
      const j = rig.joints.find((j) => j.id === c.joint);
      if (!j || !channels(j.constraint).some((ch) => ch.name === c.channel))
        throw new RangeError('unknown motion channel: ' + c.joint + '.' + c.channel);
      const key = JSON.stringify([c.kind, c.joint, c.channel]);
      if (names.has(key))
        throw new RangeError('duplicate motion channel: ' + c.joint + '.' + c.channel);
      names.add(key);
    } else if (c.kind === 'rootPosition') {
      if (![0, 1, 2].includes(c.axis)) throw new RangeError('invalid position axis');
      const key = JSON.stringify([c.kind, c.axis]);
      if (names.has(key)) throw new RangeError('duplicate root position axis');
      names.add(key);
    } else {
      unit(c.axis);
      assertOneOf(c.space, ['world', 'local'], 'invalid rotation space');
    }
  }
}

/** Return the validated matrix duration. */
function validateMatrix(definition: MotionDefinition): number {
  if (definition.matrix.length < 2 || definition.matrix[0][0] !== 0)
    throw new RangeError('motion needs at least two rows starting at zero');
  let previous = -1;
  for (const row of definition.matrix) {
    if (row.length !== definition.channels.length + 1)
      throw new RangeError('motion row width does not match channels');
    for (const v of row) finite(v, 'motion value');
    if (row[0] <= previous) throw new RangeError('motion times must strictly increase');
    [previous] = row;
  }
  return previous;
}

/** Validate contact intervals and the authored solver options. */
function validateContacts(
  rig: RigDefinition,
  definition: MotionDefinition,
  duration: number,
  basePose: Pose,
): void {
  const contacts = definition.contacts ?? [];
  for (const [i, c] of contacts.entries()) {
    if (!rig.markers.some((m) => m.id === c.marker))
      throw new RangeError('unknown motion contact: ' + c.marker);
    vector(c.target, 'contact target');
    if (
      finite(c.from, 'contact start') < 0 ||
      finite(c.to, 'contact end') > duration ||
      c.from >= c.to
    )
      throw new RangeError('invalid contact interval');
    if (finite(c.weight ?? 1, 'contact weight') <= 0)
      throw new RangeError('contact weight must be positive');
    if (contacts.slice(0, i).some((p) => p.marker === c.marker && p.from < c.to && c.from < p.to))
      throw new RangeError('overlapping contact for ' + c.marker);
  }
  constrainPose(rig, basePose);
  if (contacts.length)
    solveIK(rig, basePose, [{ marker: contacts[0].marker, target: contacts[0].target }], {
      ...definition.contactIK,
      maxIterations: 0,
    });
  if (
    definition.contactIK?.maxIterations !== undefined &&
    (!Number.isInteger(definition.contactIK.maxIterations) ||
      definition.contactIK.maxIterations < 0)
  )
    throw new RangeError('invalid contact IK maxIterations');
}

/** Validate a serializable motion matrix independently of any renderer or clock. */
export function defineMotion(rig: RigDefinition, definition: MotionDefinition): MotionClip {
  if (!definition.id) throw new TypeError('motion id is required');
  if (typeof definition.loop !== 'boolean') throw new TypeError('motion loop must be boolean');
  validateChannels(rig, definition.channels);
  const duration = validateMatrix(definition);
  const basePose = definition.basePose ?? {};
  validateContacts(rig, definition, duration, basePose);
  return freeze(
    JSON.parse(JSON.stringify({ ...definition, basePose, rigId: rig.id, duration })) as MotionClip,
  );
}

/** Deterministic sampling at any time, including reverse/multiple loops.
 * Root rotations compose in column order, using signed unwrapped angles. */
export function sampleMotion(clip: MotionClip, seconds: number): MotionSample {
  finite(seconds, 'motion time');
  let time = clip.loop ? seconds % clip.duration : Math.max(0, Math.min(clip.duration, seconds));
  if (time < 0) time += clip.duration;
  if (time === 0) time = 0;
  const rows = clip.matrix;
  let lo = 0,
    hi = rows.length - 1;
  while (hi - lo > 1) {
    const mid = Math.floor((lo + hi) / 2);
    if (readAt(rows, mid)[0] <= time) lo = mid;
    else hi = mid;
  }
  const p = readAt(rows, lo),
    q = readAt(rows, hi),
    u = (time - p[0]) / (q[0] - p[0]);
  const rootPosition = [...(clip.basePose?.root?.position ?? [0, 0, 0])] as [
    number,
    number,
    number,
  ];
  let rotation = clip.basePose?.root?.rotation ?? ([0, 0, 0, 1] as const);
  const joints = { ...clip.basePose?.joints };
  clip.channels.forEach((c, i) => {
    const a = p[i + 1],
      b = q[i + 1],
      v = c.interpolation === 'step' ? (u === 1 ? b : a) : a + (b - a) * u;
    if (c.kind === 'joint') joints[c.joint] = { ...joints[c.joint], [c.channel]: v };
    else if (c.kind === 'rootPosition') rootPosition[c.axis] = v;
    else {
      const r = axisAngle(c.axis, v);
      rotation = c.space === 'world' ? multiply(r, rotation) : multiply(rotation, r);
    }
  });
  const contacts = (clip.contacts ?? [])
    .filter(
      (c) =>
        time >= c.from && (time < c.to || (!clip.loop && time === clip.duration && c.to === time)),
    )
    .map((c) => ({ marker: c.marker, target: c.target, weight: c.weight }));
  return { time, pose: { root: { position: rootPosition, rotation }, joints }, contacts };
}

/** Contacts are solved from the sampled pose, with no state from prior frames. */
export function evaluateMotion(
  rig: RigDefinition,
  clip: MotionClip,
  seconds: number,
): MotionResult {
  if (rig.id !== clip.rigId) throw new RangeError('motion belongs to another rig');
  const sample = sampleMotion(clip, seconds);
  if (!sample.contacts.length) return { sample, result: evaluatePose(rig, sample.pose) };
  const ik = solveIK(rig, sample.pose, sample.contacts, clip.contactIK);
  return { sample, result: ik.result, ik };
}
