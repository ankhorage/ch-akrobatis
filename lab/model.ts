import { defineMotion, evaluateMotion, humanoidRig, sampleMotion } from '../src/index.ts';
import type { MotionClip, MotionDefinition, MotionChannel } from '../src/index.ts';

const rig = humanoidRig;
export function definitionOf(clip: MotionClip): MotionDefinition {
  const { rigId, duration, ...definition } = clip;
  return definition;
}

/** The terminal keyframe is editable even for a looping clip. */
export function previewAt(clip: MotionClip, time: number) {
  return evaluateMotion(rig, time === clip.duration ? { ...clip, loop: false } : clip, time);
}

export type MotionFraming = Readonly<{ minY: number; maxY: number; radius: number }>;

/** Frame the whole clip once, not the instantaneous body height.
 * A constant scale and floor position make rolling motion visually comparable. */
const framingCache = new WeakMap<MotionClip, MotionFraming>();
export function motionFraming(clip: MotionClip): MotionFraming {
  const cached = framingCache.get(clip);
  if (cached) return cached;
  let minY = 0,
    maxY = 0,
    radius = 0.7;
  for (let i = 0; i <= 24; i++) {
    const pose = previewAt(clip, (clip.duration * i) / 24).result;
    for (const j of Object.values(pose.joints)) {
      const [x, y, z] = j.position;
      minY = Math.min(minY, y - 0.13);
      maxY = Math.max(maxY, y + 0.13);
      radius = Math.max(radius, Math.hypot(x, z) + 0.14);
    }
  }
  const result = Object.freeze({ minY: minY - 0.035, maxY: maxY + 0.035, radius: radius + 0.07 });
  framingCache.set(clip, result);
  return result;
}

export function sampledRow(clip: MotionClip, time: number): number[] {
  if (!Number.isFinite(time) || time < 0 || time > clip.duration)
    throw new RangeError('Zeit ausserhalb des Clips');
  const rows = clip.matrix;
  let hi = rows.findIndex((row) => row[0] >= time);
  if (hi < 0) hi = rows.length - 1;
  if (rows[hi][0] === time) return [...rows[hi]];
  const a = rows[hi - 1],
    b = rows[hi],
    fraction = (time - a[0]) / (b[0] - a[0]);
  return [
    time,
    ...clip.channels.map((ch, i) =>
      ch.interpolation === 'step' ? a[i + 1] : a[i + 1] + (b[i + 1] - a[i + 1]) * fraction,
    ),
  ];
}

export function insertKeyframe(clip: MotionClip, time: number): MotionClip {
  if (clip.matrix.some((row) => row[0] === time)) return clip;
  const row = sampledRow(clip, time);
  return defineMotion(rig, {
    ...definitionOf(clip),
    matrix: [...clip.matrix, row].sort((a, b) => a[0] - b[0]),
  });
}

export function setMatrixCell(
  clip: MotionClip,
  row: number,
  column: number,
  value: number,
): MotionClip {
  if (!clip.matrix[row] || column < 0 || column > clip.channels.length)
    throw new RangeError('Ungültige Matrixzelle');
  const matrix = clip.matrix.map((r, i) =>
    i === row ? r.map((v, j) => (j === column ? value : v)) : r,
  );
  // Contacts ending with the clip stay attached to its final keyframe.
  const contacts =
    column === 0 && row === clip.matrix.length - 1
      ? clip.contacts?.map((c) => (c.to === clip.duration ? { ...c, to: value } : c))
      : clip.contacts;
  return defineMotion(rig, { ...definitionOf(clip), matrix, contacts });
}

export function deleteKeyframe(clip: MotionClip, row: number): MotionClip {
  if (row <= 0 || row >= clip.matrix.length - 1)
    throw new RangeError('Start und Ende bleiben erhalten');
  return defineMotion(rig, {
    ...definitionOf(clip),
    matrix: clip.matrix.filter((_, i) => i !== row),
  });
}

export function addTrack(clip: MotionClip, track: MotionChannel, initial = 0): MotionClip {
  return defineMotion(rig, {
    ...definitionOf(clip),
    channels: [...clip.channels, track],
    matrix: clip.matrix.map((row) => [...row, initial]),
  });
}

export function removeTrack(clip: MotionClip, index: number): MotionClip {
  if (!clip.channels[index]) throw new RangeError('Ungültiger Kanal');
  return defineMotion(rig, {
    ...definitionOf(clip),
    channels: clip.channels.filter((_, i) => i !== index),
    matrix: clip.matrix.map((row) => row.filter((_, i) => i !== index + 1)),
  });
}

export function setJointKeyframe(
  clip: MotionClip,
  time: number,
  joint: string,
  channel: string,
  value: number,
): MotionClip {
  let next = insertKeyframe(clip, time);
  let column = next.channels.findIndex(
    (ch) => ch.kind === 'joint' && ch.joint === joint && ch.channel === channel,
  );
  if (column < 0) {
    const track: MotionChannel = { kind: 'joint', joint, channel };
    const initial = next.basePose?.joints?.[joint]?.[channel] ?? 0;
    next = addTrack(next, track, initial);
    column = next.channels.length - 1;
  }
  return setMatrixCell(
    next,
    next.matrix.findIndex((row) => row[0] === time),
    column + 1,
    value,
  );
}

export function authoredAngle(
  clip: MotionClip,
  time: number,
  joint: string,
  channel: string,
): number {
  const sample = sampleMotion(time === clip.duration ? { ...clip, loop: false } : clip, time);
  return sample.pose.joints?.[joint]?.[channel] ?? 0;
}

export function channelLabel(channel: MotionChannel): string {
  if (channel.kind === 'joint') return channel.joint + ' / ' + channel.channel + ' (°)';
  if (channel.kind === 'rootPosition') return 'Root ' + ['X', 'Y', 'Z'][channel.axis];
  return 'Root ' + channel.space + ' ' + channel.axis.join('/') + ' (°)';
}
