# Akrobatis Rig
The mascot's canonical, renderer-independent skeleton. The existing website is intentionally separate from this package.

## Contract

- **Coordinates:** right-handed, +X character-right, +Y up, +Z forward. Lengths are in relative body units. Rotations use normalized Hamilton quaternions `[x, y, z, w]`. All authored joint angles are in degrees.
- **Rest skeleton:** the pelvis is the root; lumbar, thorax and cervical/head joints articulate the torso. A bilateral shoulder girdle, ball-type shoulders/hips, elbow/knee hinges, independent forearm twist, wrist/ankle universal joints and toe hinges form the limbs. Fixed hand nodes preserve palm geometry. Parent offsets determine fixed segment lengths; child orientation is relative to its parent.
- **Pose:** the root has a world position/rotation; joints are keyed by their stable joint ID and semantic local rotation channels. Omitted channels mean neutral (zero degrees). The solver rejects unknown IDs/channels and non-finite inputs. Valid out-of-range inputs are constrained and returned with per-channel adjustments.
- **Constraints:** hinge/twist joints have one axis; universal and ball swing uses a rotation-vector exponential map with an asymmetric coupled ellipse, rather than independent Euler clamps. Ball twist is composed before swing about the rest longitudinal axis. Mirrored limbs expose the same channel names and mirrored axes.
- **Contact markers:** the crown, head center, upper back, lateral shoulder surfaces, palms, fingertips, heels, balls of feet and toe tips are fixed local points on the rig. Their world positions come from forward kinematics. A marker may be placed at an exact world target by translating the root.
- **Output:** `evaluatePose` returns the constrained pose, limit adjustments, world transforms for every joint, and world positions of all contact markers. Any renderer can consume these values. No clock, UI, browser, Node or graphics API is used in the core; time is provided explicitly.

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
| `ik.ts` | Multi-target constrained position IK with optional root translation |
| `motion.ts` | Immutable motion matrix definitions, time sampling and contact evaluation |
| `moves/headspin.ts` | Bent-knee Headspin, compact Headspin Ball and Pencil Headspin |
| `moves/1990.ts` | Palm-supported reference motion with animated leg channels |
| `moves/flare.ts` | Straddled leg sweep with alternating palm support |
| `moves/airflare.ts` | Inverted straddled rotation with alternating palm contacts and flight |
| `moves/2000.ts` | Stacked-palm inverted spin |
| `moves/backspin.ts` | Open and tucked upper-back spins |
| `moves/headmills.ts` | Alternating upper-back/crown rolling cycle |
| `moves/nutcrackers.ts` | Shoulder-roll cycle with compact hands near pelvis |
| `moves/barrel-mills.ts` | Shoulder-roll cycle with rounded arms in front of chest |
| `moves/halos.ts` | Tilted crown-supported revolving scissor with alternating palm pushes |
| `moves/index.ts` | Canonical reference clip catalogue |
| `index.ts` | Public API |

## Inverse kinematics

```ts
import { humanoidRig, solveIK } from './src/index.ts';

const solved = solveIK(humanoidRig, {}, [
  { marker: 'palmL', target: [-0.4, 0.2, 0.45] },
  { joint: 'wristR', target: [0.4, 0.2, 0.45], weight: 2 }
]);
// solved.result.pose, solved.converged, solved.residuals
```

The solver minimizes weighted world-space position error using damped least squares with finite-difference Jacobians, projected joint limits and bounded iterations. By default it selects actuated ancestors of targets; an explicit `joints` list restricts those degrees of freedom (`[]` locks all joints). Root translation is opt-in; root orientation remains authored. Locked-pose translation has an exact weighted least-squares solution. The result reports distance per target and convergence within the specified tolerance, including unreachable and mutually inconsistent requests; position IK is local, not a global or physics solver. Pose adjustments report projection of the original authored input.

## Generic movement matrix

A move is a JSON-compatible motion definition, not a rig or renderer. Columns identify stable joint channels, world root position components or ordered root rotations in world/local space. Each row starts with time in seconds, followed by one scalar per column. Joint values and root rotations use degrees; root rotation tracks remain unwrapped (0 to 360 is a full revolution, not a zero-degree interpolation). Linear and step interpolation are supported. Loops wrap time, including negative time; one-shot clips clamp to their endpoints. Contacts use half-open time windows (the final endpoint of a one-shot clip is included). All active contacts are passed to the same IK solver; the motion evaluator exposes convergence and residuals.

```ts
import { defineMotion, evaluateMotion, humanoidRig, headspin } from './src/index.ts';

const frame = evaluateMotion(humanoidRig, headspin, 0.3);
// frame.result.joints, frame.result.markers, frame.ik?.converged

const custom = defineMotion(humanoidRig, {
  id: 'knee-bend',
  loop: false,
  channels: [{ kind: 'joint', joint: 'kneeL', channel: 'flexion' }],
  matrix: [[0, 0], [0.5, 90], [1, 0]]
});
const bent = evaluateMotion(humanoidRig, custom, 0.5);
```

The reference Headspin now follows the supplied inverted bent-knee straddle with lifted bent arms and a vertical torso. A full 360° world-Y spin repeats every .56 seconds; the separate compact Headspin Ball loops a .36-second tucked rotation with both hands fitted against the shins. The Pencil Headspin uses straight close-set legs, outstretched arms and a .42-second revolution. All three use the same fixed crown pivot and root-only contact IK. The static homepage GIF and original pictogram remain independent. The 1990 reference uses a straight right support arm, flat right palm fixed at the origin, one world-Y revolution per second and three interpolated leg channels. The Flare reference uses 33 keyframes over 1.6 seconds, a full circular pelvis and leg sweep, and alternating fixed left/right palm contacts with overlapping double-support windows. Alternating high kicks and low forward sweeps elevate the leg work; independently animated arm channels specify the swing poses; the existing position IK maintains active palm contacts. This is kinematic choreography, not a force or balance simulation. The Airflare follows the supplied GIF's frames 0 and 3–11 with a 1.8-second cycle: both palms initially support the body, the left arm carries the rotation until release, the free flight changes hands and the right palm catches before the two-hand replant closes the loop. Both hands retain separate fixed contact targets during their support intervals. The arm/leg poses and root trajectory are fitted from the visible landmarks with estimated occluded depth. The 2000 loops the inverted final spin rather than the one-time entry: both palms share the vertical pivot axis with the upper palm at back-of-hand height, and alternating leg extensions accompany the spin. Backspin open uses independently animated arms and legs over the upper-back contact with a 1.2-second revolution. Backspin Päckli uses a compact held-leg pose and a faster 0.65-second revolution. Headmills, Nutcrackers, Barrel Mills and Halos now have individual frame-fitted matrices based on the supplied GIF: frames 24–50, 72–80, 94–104 and 126–138 respectively. Rolling support moves across the rounded head, back and lateral shoulder surfaces rather than pinning the crown. Headmills and Halos alternate low hands; Nutcrackers keeps the palms together at the pelvis, while Barrel Mills holds rounded arms at chest level. The recorded two-dimensional landmarks guide the choreography, with occluded depth and seamless closure estimated within the canonical rig constraints. All thirteen clips are available through the immutable `referenceMoves` catalogue, which the lab uses for move selection. Sampling is stateless; the same input time always produces the same world transforms. The graph and constraints are separate from motion data and rendering. Other rig definitions can use the same solver and matrix format with their own joint and marker identifiers.

## Validation and boundaries

From this directory: `npm ci`, `npm run typecheck`, `npm test` (Node 24+ for local TypeScript test execution).
The core has zero runtime dependencies. TypeScript is source; consumers may compile it using their own platform toolchain.

The channel ranges are **engineering defaults for a stylized character**, not individualized clinical ROM or a physiological model. Range-of-motion reference: [CDC Normal Joint Range of Motion Study](https://archive.cdc.gov/www_cdc_gov/ncbddd/jointrom/index.html). The shoulder girdle is simplified; coupled swing is enforced per joint, but inter-joint coupling, self-collision, dynamic balance, acceleration, force constraints and orientation targets are not yet part of this rig. The solver does not guarantee a global solution or automatically smooth between different contact windows. The existing GIF does not depend on this package; the rig Headspin follows the supplied dance reference independently of the original 2D logo.

## Motion Lab

The browser editor is an adapter under `lab/`, not part of the rig API. It projects the evaluated 3D joint and marker transforms onto an orbitable canvas with pictogram and skeleton views, contact residuals, a playback clock, scrubbing and speed controls. All actual poses use `evaluateMotion`; the editor does not implement a second kinematic model.

- Select a joint and move a slider to insert or update its channel at the current playhead time. Previously unanimated channels inherit their base pose value in the other keyframes.
- Edit matrix cells directly, insert/delete intermediate keyframes, and add/remove root translation/rotation tracks. Editing the terminal time also moves contact ends that were attached to that endpoint. The terminal keyframe can be inspected even when playback loops.
- Select a reference move, or load/save a move definition as JSON using the canonical matrix format. In-session drafts are retained when switching moves. Reset restores the selected reference (or the last imported custom definition). Changes are local to the editor until exported; reference clips and homepage assets remain unchanged. Contact targets and other clip properties can be authored in the JSON definition.

From `rig/`: `npm ci`, `npm run typecheck`, `npm test`, `npm run build:site`. The build compiles the existing TypeScript with rewritten relative imports, copies the static homepage and public root assets unchanged, and writes `../dist/lab/index.html` plus modules and CSS. Serve `../dist` with any static HTTP server; Vercel uses the same build from the repository root. The editor is at `/lab/index.html`. It respects the system color scheme and starts paused in the front projection of the monochrome pictogram; joint highlighting appears in skeleton view. No runtime package is added to the core or lab.
