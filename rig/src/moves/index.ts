import { headspin } from './headspin.ts';
import { nineteenNinety } from './1990.ts';
import { flare } from './flare.ts';
import { airflare } from './airflare.ts';
import type { MotionClip } from '../motion.ts';

export { headspin, nineteenNinety, flare, airflare };
/** Canonical, immutable reference clips; consumers need no move-specific logic. */
export const referenceMoves:readonly MotionClip[]=Object.freeze([headspin,nineteenNinety,flare,airflare]);
