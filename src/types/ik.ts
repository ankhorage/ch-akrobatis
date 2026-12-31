import type { Vec3 } from '../features/rig/math.ts';

import type { PoseResult } from './rig.ts';

export type IKTarget = Readonly<
  ({ joint: string; marker?: never } | { marker: string; joint?: never }) & {
    target: Vec3;
    weight?: number;
  }
>;
export type IKOptions = Readonly<{
  allowRootTranslation?: boolean;
  damping?: number;
  /** Allowed actuated joints; omitted selects target ancestors, [] locks all. */
  joints?: readonly string[];
  maxIterations?: number;
  tolerance?: number;
}>;
export type IKResult = Readonly<{
  converged: boolean;
  iterations: number;
  residuals: readonly Readonly<{ distance: number; position: Vec3; target: IKTarget }>[];
  result: PoseResult;
}>;
