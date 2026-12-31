import type {
  Channel,
  JointConstraint,
  JointDefinition,
  MarkerDefinition,
} from '../../types/rig.ts';

import { scale, X, Y, Z, ZERO } from './math.ts';
import type { Vec3 } from './math.ts';
import { defineRig } from './topology.ts';

const neg = (v: Vec3): Vec3 => scale(v, -1);
const ch = (name: string, axis: Vec3, min: number, max: number): Channel => ({
  name,
  axis,
  min,
  max,
});
const fixed: JointConstraint = { kind: 'fixed' };
const hinge = (name: string, axis: Vec3, min: number, max: number): JointConstraint => ({
  kind: 'hinge',
  channel: ch(name, axis, min, max),
});
const twist = (name: string, axis: Vec3, min: number, max: number): JointConstraint => ({
  kind: 'twist',
  channel: ch(name, axis, min, max),
});
const universal = (a: Channel, b: Channel): JointConstraint => ({
  kind: 'universal',
  swing: [a, b],
});
const ball = (a: Channel, b: Channel, c: Channel): JointConstraint => ({
  kind: 'ball',
  swing: [a, b],
  twist: c,
});
const axial = (
  flex: number,
  extension: number,
  bend: number,
  twistRange: number,
): JointConstraint =>
  ball(
    ch('flexion', X, -extension, flex),
    ch('sideBend', neg(Z), -bend, bend),
    ch('axialRotation', Y, -twistRange, twistRange),
  );
const j = (
  id: string,
  parent: null | string,
  offset: Vec3,
  constraint: JointConstraint = fixed,
): JointDefinition => ({ id, parent, offset, constraint });

/** Canonical mascot rest skeleton; length units are relative, not clinical
 * anthropometry. The non-clinical limits are deliberately configurable data. */
const joints: JointDefinition[] = [
  j('pelvis', null, ZERO),
  j('lumbar', 'pelvis', [0, 0.1, 0], axial(30, 20, 20, 18)),
  j('thorax', 'lumbar', [0, 0.2, 0], axial(25, 15, 20, 35)),
  j('neck', 'thorax', [0, 0.18, 0], axial(35, 35, 30, 45)),
  j('head', 'neck', [0, 0.13, 0], axial(20, 20, 15, 20)),
];
const markers: MarkerDefinition[] = [
  { id: 'crown', joint: 'head', offset: [0, 0.125, 0] },
  { id: 'headCenter', joint: 'head', offset: ZERO },
  { id: 'upperBack', joint: 'thorax', offset: [0, 0.035, -0.12] },
  { id: 'shoulderSideL', joint: 'thorax', offset: [-0.24, 0.16, 0] },
  { id: 'shoulderSideR', joint: 'thorax', offset: [0.24, 0.16, 0] },
];
for (const [side, s] of [
  ['L', -1],
  ['R', 1],
] as const) {
  const id = (name: string) => name + side;
  const outward = scale(Z, s),
    inward = neg(outward),
    pronation = scale(neg(Y), s);
  joints.push(
    j(
      id('clavicle'),
      'thorax',
      [s * 0.055, 0.125, 0],
      universal(ch('elevation', outward, -15, 35), ch('protraction', scale(Y, -s), -20, 30)),
    ),
    j(
      id('shoulder'),
      id('clavicle'),
      [s * 0.13, 0, 0],
      ball(
        ch('flexion', neg(X), -50, 155),
        ch('abduction', outward, -35, 155),
        ch('axialRotation', pronation, -85, 90),
      ),
    ),
    j(id('elbow'), id('shoulder'), [0, -0.3, 0], hinge('flexion', neg(X), 0, 150)),
    j(id('forearm'), id('elbow'), ZERO, twist('pronation', pronation, -85, 85)),
    j(
      id('wrist'),
      id('forearm'),
      [0, -0.255, 0],
      universal(ch('flexion', neg(X), -75, 80), ch('deviation', outward, -30, 20)),
    ),
    j(id('hand'), id('wrist'), [0, -0.085, 0]),
    j(
      id('hip'),
      'pelvis',
      [s * 0.1, 0, 0],
      ball(
        ch('flexion', neg(X), -30, 125),
        ch('abduction', outward, -30, 60),
        ch('axialRotation', pronation, -45, 45),
      ),
    ),
    j(id('knee'), id('hip'), [0, -0.43, 0], hinge('flexion', X, 0, 150)),
    j(
      id('ankle'),
      id('knee'),
      [0, -0.43, 0],
      universal(ch('dorsiflexion', neg(X), -50, 25), ch('inversion', inward, -20, 35)),
    ),
    j(id('toe'), id('ankle'), [0, -0.055, 0.15], hinge('extension', neg(X), -35, 70)),
  );
  markers.push(
    { id: id('palm'), joint: id('hand'), offset: [0, 0, 0.025] },
    { id: id('fingertips'), joint: id('hand'), offset: [0, -0.09, 0] },
    { id: id('heel'), joint: id('ankle'), offset: [0, -0.055, -0.065] },
    { id: id('ballOfFoot'), joint: id('toe'), offset: ZERO },
    { id: id('toeTip'), joint: id('toe'), offset: [0, 0, 0.065] },
  );
}
export const humanoidRig = defineRig('akrobatis-humanoid-v1', joints, markers);
