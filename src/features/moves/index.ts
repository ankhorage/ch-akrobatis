import { headspin, headspinBall, headspinPencil } from './headspin.ts';
import { nineteenNinety } from './1990.ts';
import { flare } from './flare.ts';
import { airflare } from './airflare.ts';
import { twoThousand } from './2000.ts';
import { backspinOpen, backspinPack } from './backspin.ts';
import { windmill } from './windmill.ts';
import type { MotionClip } from '../motion/motion.ts';

export {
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
