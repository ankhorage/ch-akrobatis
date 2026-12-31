# Akrobatis Rig
The mascot's canonical, renderer-independent skeleton. The existing website is intentionally separate from this package.

## Contract

- **Coordinates:** right-handed, +X character-right, +Y up, +Z forward. Lengths are in relative body units. Rotations use normalized Hamilton quaternions `[x, y, z, w]`. All authored joint angles are in degrees.
- **Rest skeleton:** the pelvis is the root; lumbar, thorax and cervical/head joints articulate the torso. A bilateral shoulder girdle, ball-type shoulders/hips, elbow/knee hinges, independent forearm twist, wrist/ankle universal joints and toe hinges form the limbs. Fixed hand nodes preserve palm geometry. Parent offsets determine fixed segment lengths; child orientation is relative to its parent.
- **Pose:** the root has a world position/rotation; joints are keyed by their stable joint ID and semantic local rotation channels. Omitted channels mean neutral (zero degrees). The solver rejects unknown IDs/channels and non-finite inputs. Valid out-of-range inputs are constrained and returned with per-channel adjustments.
- **Constraints:** hinge/twist joints have one axis; universal and ball swing uses a rotation-vector exponential map with an asymmetric coupled ellipse, rather than independent Euler clamps. Ball twist is composed before swing about the rest longitudinal axis. Mirrored limbs expose the same channel names and mirrored axes.
- **Contact markers:** the crown, head center, palms, fingertips, heels, balls of feet and toe tips are fixed local points on the rig. Their world positions come from forward kinematics. A marker may be placed at an exact world target by translating the root.
- **Output:** `evaluatePose` returns the constrained pose, limit adjustments, world transforms for every joint, and world positions of all contact markers. Any renderer can consume these values. No clock, UI, browser, Node, graphics API or animation sequence is used in the core.

```ts
import { humanoidRig, evaluatePose, placeMarker, axisAngle, Z } from './src/index.ts';

const pose = {
  root: { rotation: axisAngle(Z, 180) },
  joints: {
    hipL: { flexion: 45, abduction: 25 },
    kneeL: { flexion: 90 },
    elbowR: { flexion: 70 }
  }
};

const positioned = placeMarker(humanoidRig, pose, 'crown', [0, 0, 0]);
const result = evaluatePose(humanoidRig, positioned);
// result.joints.hipL.position, result.markers.palmR, result.adjustments
```

## Source layout

| Module | Responsibility |
|---|---|
| `math.ts` | Vector, quaternion and rigid-transform operations |
| `types.ts` | Typed contracts |
| `topology.ts` | Immutable graph definition, local-axis and hierarchy validation |
| `humanoid.ts` | Single canonical joint graph, proportions, motion limits and markers |
| `constraints.ts` | Joint-specific projection into permitted angles and rotation composition |
| `kinematics.ts` | Constraint application, forward kinematics, exact single-marker translation |
| `index.ts` | Public API |

The graph and constraints are deliberately separate from future motion clips and rendering. A second rig can be defined by passing a compatible graph to `defineRig`; the solver remains unchanged.

## Validation and boundaries

From this directory: `npm ci`, `npm run typecheck`, `npm test` (Node 24+ for local TypeScript test execution).
The core has zero runtime dependencies. TypeScript is source; consumers may compile it using their own platform toolchain.

The channel ranges are **engineering defaults for a stylized character**, not individualized clinical ROM or a physiological model. Range-of-motion reference: [CDC Normal Joint Range of Motion Study](https://archive.cdc.gov/www_cdc_gov/ncbddd/jointrom/index.html). The shoulder girdle is simplified; coupled swing is enforced per joint, but inter-joint coupling, self-collision, inverse kinematics, dynamic balance, acceleration and force constraints are not yet part of this rig. The existing GIF does not depend on this package; the new skeleton is not yet visually fitted to the approved logo.
