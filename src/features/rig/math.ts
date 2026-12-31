/** Right-handed, Hamilton convention. Angles are degrees at the API boundary. */
export type Vec3 = readonly [number, number, number];
export type Quaternion = readonly [number, number, number, number]; // x, y, z, w
export type Transform = Readonly<{ position: Vec3; rotation: Quaternion }>;

export const ZERO: Vec3 = Object.freeze([0, 0, 0] as const);
export const IDENTITY: Quaternion = Object.freeze([0, 0, 0, 1] as const);
export const X: Vec3 = Object.freeze([1, 0, 0] as const);
export const Y: Vec3 = Object.freeze([0, 1, 0] as const);
export const Z: Vec3 = Object.freeze([0, 0, 1] as const);
const EPS = 1e-10;

/*** Read a required array element, rejecting malformed rows or coordinates. */
export function readAt<T>(values: readonly T[], index: number): T {
  if (!Number.isInteger(index) || index < 0 || index >= values.length)
    throw new RangeError('missing array element: ' + index);
  const { [index]: value } = values;
  if (value === undefined) throw new RangeError('missing array element: ' + index);
  return value;
}

export function finite(value: number, name: string): number {
  if (!Number.isFinite(value)) throw new RangeError(name + ' must be finite');
  return value;
}
/** Check tuple lengths at the runtime API boundary. */
function checkTuple(value: unknown, count: number, message: string): void {
  if (!Array.isArray(value) || value.length !== count) throw new TypeError(message);
}
export function vector(v: Vec3, name = 'vector'): Vec3 {
  checkTuple(v, 3, name + ' must have three components');
  return [finite(v[0], name), finite(v[1], name), finite(v[2], name)];
}
export function add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}
export function sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}
export function scale(v: Vec3, s: number): Vec3 {
  return [v[0] * s, v[1] * s, v[2] * s];
}
export function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
export function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}
export function length(v: Vec3): number {
  return Math.hypot(...v);
}
export function unit(v: Vec3): Vec3 {
  const a = vector(v, 'axis'),
    n = length(a);
  if (n < EPS) throw new RangeError('axis must be nonzero');
  return scale(a, 1 / n);
}
export function normalize(q: Quaternion): Quaternion {
  checkTuple(q, 4, 'quaternion must have four components');
  const n = Math.hypot(...q.map((v) => finite(v, 'quaternion')));
  if (n < EPS) throw new RangeError('quaternion must be nonzero');
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}
export function multiply(a: Quaternion, b: Quaternion): Quaternion {
  const [x, y, z, w] = a,
    [i, j, k, l] = b;
  return normalize([
    w * i + x * l + y * k - z * j,
    w * j - x * k + y * l + z * i,
    w * k + x * j - y * i + z * l,
    w * l - x * i - y * j - z * k,
  ]);
}
export function axisAngle(axis: Vec3, degrees: number): Quaternion {
  const a = unit(axis),
    h = (finite(degrees, 'angle') * Math.PI) / 360;
  return [a[0] * Math.sin(h), a[1] * Math.sin(h), a[2] * Math.sin(h), Math.cos(h)];
}
/** Exponential map: vector direction is the axis, magnitude is the angle. */
export function rotationVector(degrees: Vec3): Quaternion {
  const angle = length(degrees);
  return angle < EPS ? IDENTITY : axisAngle(scale(degrees, 1 / angle), angle);
}
export function rotate(q: Quaternion, v: Vec3): Vec3 {
  const [x, y, z, w] = normalize(q),
    a: Vec3 = [x, y, z];
  const t = scale(cross(a, v), 2);
  return add(v, add(scale(t, w), cross(a, t)));
}
export function compose(parent: Transform, local: Transform): Transform {
  return {
    position: add(parent.position, rotate(parent.rotation, local.position)),
    rotation: multiply(parent.rotation, local.rotation),
  };
}
