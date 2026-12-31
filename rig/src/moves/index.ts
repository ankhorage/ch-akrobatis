import { headspin, headspinBall, headspinPencil } from './headspin.ts';
import { nineteenNinety } from './1990.ts';
import { flare } from './flare.ts';
import { airflare } from './airflare.ts';
import { twoThousand } from './2000.ts';
import { backspinOpen, backspinPack } from './backspin.ts';
import { headmills } from './headmills.ts';
import { nutcrackers } from './nutcrackers.ts';
import { barrelMills } from './barrel-mills.ts';
import { halos } from './halos.ts';
import type { MotionClip } from '../motion.ts';

export { headspin, nineteenNinety, flare, airflare, twoThousand, backspinOpen, backspinPack, headspinBall, headmills, nutcrackers, barrelMills, halos, headspinPencil };
/** Canonical, immutable reference clips; consumers need no move-specific logic. */
export const referenceMoves:readonly MotionClip[]=Object.freeze([headspin,nineteenNinety,flare,airflare,twoThousand,backspinOpen,backspinPack,headspinBall,headmills,nutcrackers,barrelMills,halos,headspinPencil]);
