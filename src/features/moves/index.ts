import type { MotionClip } from '../motion/motion.ts';

import { nineteenNinety } from './1990.ts';
import { twoThousand } from './2000.ts';
import { airflare } from './airflare.ts';
import { backspinOpen, backspinPack } from './backspin.ts';
import { flare } from './flare.ts';
import { headspin, headspinBall, headspinPencil } from './headspin.ts';
import { windmill } from './windmill.ts';

export {
  airflare,
  backspinOpen,
  backspinPack,
  flare,
  headspin,
  headspinBall,
  headspinPencil,
  nineteenNinety,
  twoThousand,
  windmill,
};
/** Canonical, immutable reference clips; consumers need no move-specific logic. */
export const referenceMoves: readonly MotionClip[] = Object.freeze([
  headspin,
  nineteenNinety,
  flare,
  airflare,
  twoThousand,
  backspinOpen,
  backspinPack,
  headspinBall,
  headspinPencil,
  windmill,
]);
