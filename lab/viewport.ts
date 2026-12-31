import { humanoidRig, length, sub } from '../src/index.ts';
import type { PoseResult, Vec3 } from '../src/index.ts';
import type { MotionFraming } from './model.ts';

export type ViewMode = 'mascot' | 'skeleton';
export type Camera = { yaw: number; pitch: number };
type Projected = { x: number; y: number; depth: number };

const rig = humanoidRig;
const widthFor = (id: string) => {
  // Rounded stroke proportions follow the original one-colour pictogram.
  if (id.startsWith('clavicle')) return 0.083;
  if (id.startsWith('shoulder')) return 0.095;
  if (id.startsWith('hip') || id.startsWith('knee')) return 0.145;
  if (id.startsWith('ankle')) return 0.14;
  if (id.startsWith('toe')) return 0.115;
  if (id.startsWith('elbow')) return 0.116;
  if (id.startsWith('wrist')) return 0.116;
  if (id.startsWith('hand')) return 0.11;
  if (id === 'lumbar' || id === 'thorax') return 0.2;
  if (id === 'neck') return 0.12;
  if (id === 'head') return 0.04;
  return 0.075;
};

export class RigViewport {
  private points = new Map<string, Projected>();
  constructor(private canvas: HTMLCanvasElement) {}
  pick(x: number, y: number): string | undefined {
    // Coordinates are local CSS pixels, independent of device pixel ratio.
    let best = 17,
      bestDepth = -Infinity,
      selected: string | undefined;
    for (const [id, p] of this.points) {
      const distance = Math.hypot(p.x - x, p.y - y);
      if (distance < best - 1 || (Math.abs(distance - best) <= 1 && p.depth > bestDepth)) {
        best = distance;
        bestDepth = p.depth;
        selected = id;
      }
    }
    return selected;
  }
  draw(
    pose: PoseResult,
    camera: Camera,
    mode: ViewMode,
    selected: string,
    showContacts: boolean,
    activeMarkers: readonly string[],
    framing: MotionFraming,
  ) {
    const c = this.canvas,
      ctx = c.getContext('2d');
    if (!ctx) return;
    const w = c.clientWidth,
      h = c.clientHeight,
      dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    if (!w || !h) return;
    const css = getComputedStyle(c),
      color = (name: string) => css.getPropertyValue(name).trim();
    const ink = color('--ink'),
      accent = color('--accent'),
      grid = color('--grid'),
      muted = color('--muted'),
      panel = color('--stage');
    const { minY, maxY, radius } = framing;
    const centerY = (minY + maxY) / 2;
    const zoom = Math.min(w / (2 * radius + 0.28), h / (maxY - minY + 0.46 + radius * 0.32));
    const yaw = (camera.yaw * Math.PI) / 180,
      pitch = (camera.pitch * Math.PI) / 180;
    const cy = Math.cos(yaw),
      sy = Math.sin(yaw),
      cp = Math.cos(pitch),
      sp = Math.sin(pitch);
    const project = (p: Vec3): Projected => {
      const x = cy * p[0] - sy * p[2],
        z = sy * p[0] + cy * p[2],
        y = p[1] - centerY;
      return { x: w / 2 + x * zoom, y: h / 2 - (cp * y - sp * z) * zoom, depth: sp * y + cp * z };
    };
    const line = (a: Projected, b: Projected, stroke: string, width: number) => {
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.strokeStyle = stroke;
      ctx.lineWidth = width;
      ctx.lineCap = 'round';
      ctx.stroke();
    };
    const circle = (p: Projected, r: number, fill: string, stroke?: string, weight = 1) => {
      ctx.beginPath();
      ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
      ctx.fillStyle = fill;
      ctx.fill();
      if (stroke) {
        ctx.strokeStyle = stroke;
        ctx.lineWidth = weight;
        ctx.stroke();
      }
    };

    const tapered = (a: Projected, b: Projected, stroke: string, from: number, to: number) => {
      // A planted palm has a thinner contact surface than a pictogram forearm.
      const distance = Math.hypot(b.x - a.x, b.y - a.y);
      if (distance < 1e-6) {
        circle(a, Math.max(from, to) / 2, stroke);
        return;
      }
      const nx = (a.y - b.y) / distance,
        ny = (b.x - a.x) / distance;
      ctx.beginPath();
      ctx.moveTo(a.x + (nx * from) / 2, a.y + (ny * from) / 2);
      ctx.lineTo(b.x + (nx * to) / 2, b.y + (ny * to) / 2);
      ctx.lineTo(b.x - (nx * to) / 2, b.y - (ny * to) / 2);
      ctx.lineTo(a.x - (nx * from) / 2, a.y - (ny * from) / 2);
      ctx.closePath();
      ctx.fillStyle = stroke;
      ctx.fill();
      circle(a, from / 2, stroke);
      circle(b, to / 2, stroke);
    };

    // World-space ground grid and contact origin, not a decorative background.
    const extent = 1.4;
    for (let i = -7; i <= 7; i++) {
      const a = i * 0.2;
      line(project([a, 0, -extent]), project([a, 0, extent]), grid, i === 0 ? 1.2 : 0.65);
      line(project([-extent, 0, a]), project([extent, 0, a]), grid, i === 0 ? 1.2 : 0.65);
    }
    circle(project([0, 0, 0]), 3, accent);
    this.points = new Map(Object.entries(pose.joints).map(([id, t]) => [id, project(t.position)]));
    const primitives: { depth: number; draw: () => void }[] = [];
    for (const joint of rig.joints) {
      if (!joint.parent) continue;
      if (mode === 'mascot' && joint.id === 'head') continue; // disconnected head is part of the pictogram
      const a = this.points.get(joint.parent)!;
      let b = this.points.get(joint.id)!;
      if (mode === 'mascot' && joint.id === 'neck') {
        // Leave a visible gap between the torso and the separate round head.
        const from = pose.joints[joint.parent].position,
          to = pose.joints[joint.id].position;
        b = project([
          from[0] + (to[0] - from[0]) * 0.5,
          from[1] + (to[1] - from[1]) * 0.5,
          from[2] + (to[2] - from[2]) * 0.5,
        ]);
      }
      if (length(sub(pose.joints[joint.id].position, pose.joints[joint.parent].position)) < 1e-8)
        continue;
      const active = mode === 'skeleton' && (joint.id === selected || joint.parent === selected);
      const supportingPalm = ['L', 'R'].find(
        (side) =>
          activeMarkers.includes('palm' + side) &&
          (joint.id === 'wrist' + side || joint.id === 'hand' + side),
      );
      primitives.push({
        depth: (a.depth + b.depth) / 2,
        draw: () => {
          if (mode === 'mascot' && supportingPalm) {
            if (joint.id.startsWith('wrist'))
              tapered(a, b, ink, widthFor(joint.id) * zoom, 0.05 * zoom);
            else line(a, b, ink, 0.05 * zoom);
          } else
            line(
              a,
              b,
              active ? accent : ink,
              mode === 'mascot' ? widthFor(joint.id) * zoom : active ? 4 : 2.2,
            );
        },
      });
      if (mode === 'mascot' && supportingPalm && joint.id.startsWith('hand')) {
        const tip = project(pose.markers['fingertips' + supportingPalm]);
        primitives.push({
          depth: (b.depth + tip.depth) / 2,
          draw: () => line(b, tip, ink, 0.05 * zoom),
        });
      }
    }
    const head = this.points.get('head')!;
    if (mode === 'mascot') {
      primitives.push({
        depth: head.depth,
        draw: () => {
          // A small negative-space ring preserves the sign-like detached head.
          circle(head, 0.137 * zoom, panel);
          circle(head, 0.125 * zoom, ink);
        },
      });
    } else {
      for (const [id, p] of this.points) {
        primitives.push({
          depth: p.depth,
          draw: () =>
            circle(
              p,
              id === selected ? 6 : 3.6,
              panel,
              id === selected ? accent : muted,
              id === selected ? 2.5 : 1.3,
            ),
        });
      }
      primitives.push({
        depth: head.depth - 0.001,
        draw: () => {
          ctx.beginPath();
          ctx.arc(head.x, head.y, 0.125 * zoom, 0, Math.PI * 2);
          ctx.strokeStyle = muted;
          ctx.lineWidth = 1;
          ctx.stroke();
        },
      });
    }
    primitives.sort((a, b) => a.depth - b.depth).forEach((p) => p.draw());
    if (showContacts) {
      for (const [id, position] of Object.entries(pose.markers)) {
        const p = project(position),
          active = activeMarkers.includes(id);
        circle(p, active ? 5 : 2.6, active ? accent : panel, active ? panel : muted, 1.3);
        if (active) {
          ctx.font = '600 11px system-ui';
          ctx.textAlign = 'left';
          ctx.fillStyle = accent;
          ctx.fillText(id, p.x + 10, p.y + 4);
        }
      }
    }
  }
}
