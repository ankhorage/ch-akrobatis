import { channels, defineMotion, headspin, humanoidRig, referenceMoves } from '../src/index.ts';
import type { MotionClip, MotionDefinition, MotionChannel, Vec3 } from '../src/index.ts';
import {
  addTrack,
  removeTrack,
  authoredAngle,
  channelLabel,
  definitionOf,
  deleteKeyframe,
  insertKeyframe,
  motionFraming,
  previewAt,
  setJointKeyframe,
  setMatrixCell,
} from './model.ts';
import { RigViewport } from './viewport.ts';
import type { Camera, ViewMode } from './viewport.ts';

const rig = humanoidRig;
function el<T extends HTMLElement>(id: string): T {
  const element = document.getElementById(id);
  if (!element) throw new Error('Missing lab element: ' + id);
  return element as T;
}
const canvas = el<HTMLCanvasElement>('viewport'),
  viewport = new RigViewport(canvas);
const play = el<HTMLButtonElement>('play'),
  scrub = el<HTMLInputElement>('scrub'),
  speed = el<HTMLSelectElement>('speed');
const selectJoint = el<HTMLSelectElement>('joint'),
  jointFields = el('joint-fields');
const moveSelect = el<HTMLSelectElement>('move-select');
const referenceIds = new Set(referenceMoves.map((move) => move.id));
const baselines = new Map(referenceMoves.map((move) => [move.id, move]));
const drafts = new Map(baselines);
const yaw = el<HTMLInputElement>('yaw'),
  pitch = el<HTMLInputElement>('pitch');
const contacts = el<HTMLInputElement>('contacts'),
  loop = el<HTMLInputElement>('loop');
const matrix = el<HTMLTableElement>('matrix'),
  message = el('message');
const rootTrack = el<HTMLSelectElement>('root-track');
const axes: readonly Vec3[] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];
const rootTracks: MotionChannel[] = [
  ...[0, 1, 2].map((a) => ({ kind: 'rootPosition' as const, axis: a as 0 | 1 | 2 })),
  ...(['world', 'local'] as const).flatMap((space) =>
    axes.map((axis) => ({ kind: 'rootRotation' as const, space, axis })),
  ),
];
const addRow = el<HTMLButtonElement>('add-row');
let clip: MotionClip = headspin,
  time = 0,
  playing = false,
  mode: ViewMode = 'mascot',
  selected = 'hipL';
let camera: Camera = { yaw: 0, pitch: 0 },
  raf = 0,
  lastStamp = 0;
let controls: { name: string; input: HTMLInputElement; value: HTMLOutputElement }[] = [];
let matrixRows: HTMLTableRowElement[] = [];
let contactClip: MotionClip | undefined;
const contactValues = new Map<string, HTMLSpanElement>();
const timeLabel = (t: number) => t.toFixed(3);
const moveLabels: Readonly<Record<string, string>> = {
  'headspin-pencil': 'Pencil Headspin',
  'backspin-open': 'Backspin offen',
  'backspin-pack': 'Backspin Päckli',
};
const moveTitle = (id: string) =>
  moveLabels[id] ??
  id
    .split('-')
    .map((word) => word.charAt(0).toUpperCase() + word.slice(1))
    .join(' ');
const degree = (n: number) => Number(n.toFixed(1)) + '°';
const error = (err: unknown) => {
  message.textContent = err instanceof Error ? err.message : String(err);
};
const pause = () => {
  playing = false;
  lastStamp = 0;
  cancelAnimationFrame(raf);
  play.textContent = 'Abspielen';
  play.setAttribute('aria-label', 'Abspielen');
};
function editTime() {
  if (!clip.matrix.some((r) => r[0] === time))
    time = Math.min(clip.duration, Math.round(time * 1000) / 1000);
  return time;
}
function setTime(t: number) {
  time = Math.max(0, Math.min(clip.duration, t));
  render();
}

for (const j of rig.joints) {
  const option = document.createElement('option');
  option.value = j.id;
  option.textContent = j.id;
  selectJoint.append(option);
}

function buildJointFields() {
  selectJoint.value = selected;
  jointFields.replaceChildren();
  controls = [];
  const joint = rig.joints.find((j) => j.id === selected)!;
  for (const ch of channels(joint.constraint)) {
    const wrap = document.createElement('div');
    wrap.className = 'joint-control';
    const input = document.createElement('input');
    input.type = 'range';
    input.min = String(ch.min);
    input.max = String(ch.max);
    input.step = '.1';
    input.id = 'channel-' + ch.name;
    const label = document.createElement('label');
    label.htmlFor = input.id;
    label.textContent = ch.name;
    const value = document.createElement('output');
    value.htmlFor = input.id;
    wrap.append(label, value, input);
    jointFields.append(wrap);
    controls.push({ name: ch.name, input, value });
    input.addEventListener('input', () => {
      pause();
      try {
        const next = setJointKeyframe(clip, editTime(), selected, ch.name, input.valueAsNumber);
        clip = next;
        message.textContent = '';
        buildMatrix();
        render();
      } catch (err) {
        error(err);
        render();
      }
    });
  }
  if (!controls.length) {
    const p = document.createElement('p');
    p.className = 'hint';
    p.textContent = 'Dieses Gelenk besitzt keine lokalen Rotationskanäle.';
    jointFields.append(p);
  }
}
function chooseJoint(id: string) {
  selected = id;
  buildJointFields();
  render();
}

function render() {
  const frame = previewAt(clip, time),
    pose = frame.result;
  const active = frame.sample.contacts.flatMap((t) => (t.marker !== undefined ? [t.marker] : []));
  viewport.draw(pose, camera, mode, selected, contacts.checked, active, motionFraming(clip));
  scrub.max = String(clip.duration);
  scrub.value = String(time);
  el('time-readout').textContent = timeLabel(time) + ' / ' + timeLabel(clip.duration) + ' s';
  el('frame-state').textContent = timeLabel(time) + ' s';
  const status = el('rig-state');
  status.textContent = frame.ik
    ? frame.ik.converged
      ? 'Kontakt fixiert'
      : 'IK-Ziel nicht erreicht'
    : 'Kein aktiver Kontakt';
  status.removeAttribute('data-ok');
  if (frame.ik) status.dataset.ok = String(frame.ik.converged);
  // Keep one row per declared marker throughout playback. Switching from
  // one to two active contacts must not change the inspector's dimensions.
  if (contactClip !== clip) {
    contactClip = clip;
    const state = el('contact-state');
    state.replaceChildren();
    contactValues.clear();
    for (const marker of new Set((clip.contacts ?? []).map((c) => c.marker))) {
      const row = document.createElement('div');
      row.className = 'contact-item';
      const name = document.createElement('span');
      name.textContent = marker;
      const value = document.createElement('span');
      row.append(name, value);
      state.append(row);
      contactValues.set(marker, value);
    }
    if (!contactValues.size) {
      const p = document.createElement('p');
      p.className = 'hint';
      p.textContent = 'Keine fixierten Kontakte in diesem Move.';
      state.append(p);
    }
  }
  for (const [marker, value] of contactValues) {
    const residual = frame.ik?.residuals.find((r) => r.target.marker === marker);
    const label = residual ? residual.distance.toFixed(5) : 'inaktiv';
    const tone = residual
      ? residual.distance <= (clip.contactIK?.tolerance ?? 0.0001)
        ? 'good'
        : 'bad'
      : 'inactive';
    if (value.textContent !== label) value.textContent = label;
    if (value.className !== tone) value.className = tone;
  }
  for (const control of controls) {
    const requested = authoredAngle(clip, time, selected, control.name);
    const applied = pose.pose.joints[selected][control.name];
    if (document.activeElement !== control.input || playing)
      control.input.value = String(requested);
    control.value.textContent =
      Math.abs(requested - applied) > 0.05
        ? degree(requested) + ' → ' + degree(applied)
        : degree(applied);
  }
  el('yaw-label').textContent = degree(camera.yaw);
  el('pitch-label').textContent = degree(camera.pitch);
  yaw.value = String(camera.yaw);
  pitch.value = String(camera.pitch);
  matrixRows.forEach((row, i) => row.classList.toggle('current', clip.matrix[i]?.[0] === time));
  addRow.disabled = clip.matrix.some(
    (r) => r[0] === Math.min(clip.duration, Math.round(time * 1000) / 1000),
  );
}

function buildMatrix() {
  el('move-title').textContent = moveTitle(clip.id);
  loop.checked = clip.loop;
  el('matrix-info').textContent =
    clip.matrix.length +
    ' Keyframes · ' +
    clip.channels.length +
    ' Kanäle · ' +
    timeLabel(clip.duration) +
    ' s';
  matrix.replaceChildren();
  matrixRows = [];
  rootTrack.replaceChildren();
  const placeholder = document.createElement('option');
  placeholder.textContent = 'Root-Kanal hinzufügen …';
  placeholder.value = '';
  rootTrack.append(placeholder);
  rootTracks.forEach((track, index) => {
    const exists = clip.channels.some((c) =>
      track.kind === 'rootPosition'
        ? c.kind === 'rootPosition' && c.axis === track.axis
        : c.kind === 'rootRotation' &&
          track.kind === 'rootRotation' &&
          c.space === track.space &&
          c.axis.every((n, i) => n === track.axis[i]),
    );
    if (exists) return;
    const option = document.createElement('option');
    option.value = String(index);
    option.textContent = channelLabel(track);
    rootTrack.append(option);
  });
  rootTrack.disabled = rootTrack.options.length === 1;
  const thead = matrix.createTHead(),
    header = thead.insertRow();
  for (const label of ['Frame', 'Zeit (s)', ...clip.channels.map(channelLabel), '']) {
    const th = document.createElement('th');
    th.scope = 'col';
    th.textContent = label;
    header.append(th);
  }
  clip.channels.forEach((channel, index) => {
    const button = document.createElement('button');
    button.className = 'remove-track';
    button.textContent = '×';
    button.setAttribute('aria-label', 'Kanal ' + channelLabel(channel) + ' entfernen');
    button.onclick = () => {
      pause();
      try {
        clip = removeTrack(clip, index);
        message.textContent = '';
        buildMatrix();
        render();
      } catch (err) {
        error(err);
      }
    };
    header.cells[index + 2].append(button);
  });
  const body = matrix.createTBody();
  clip.matrix.forEach((row, i) => {
    const tr = body.insertRow();
    matrixRows.push(tr);
    const select = tr.insertCell(),
      button = document.createElement('button');
    button.textContent = '▶ ' + (i + 1);
    button.setAttribute('aria-label', 'Keyframe ' + (i + 1) + ' anzeigen');
    button.onclick = () => {
      pause();
      setTime(row[0]);
    };
    select.append(button);
    row.forEach((value, j) => {
      const td = tr.insertCell(),
        input = document.createElement('input');
      input.type = 'number';
      input.step = 'any';
      input.value = String(value);
      input.setAttribute(
        'aria-label',
        'Keyframe ' + (i + 1) + ', ' + (j === 0 ? 'Zeit' : channelLabel(clip.channels[j - 1])),
      );
      if (i === 0 && j === 0) input.disabled = true;
      input.onchange = () => {
        pause();
        try {
          if (!Number.isFinite(input.valueAsNumber))
            throw new Error('Bitte eine gültige Zahl eingeben.');
          const old = clip.matrix[i][0];
          clip = setMatrixCell(clip, i, j, input.valueAsNumber);
          if (time === old && j === 0) time = input.valueAsNumber;
          time = Math.min(time, clip.duration);
          message.textContent = '';
          buildMatrix();
          render();
        } catch (err) {
          error(err);
          input.value = String(clip.matrix[i][j]);
        }
      };
      td.append(input);
    });
    const td = tr.insertCell(),
      remove = document.createElement('button');
    remove.textContent = '×';
    remove.setAttribute('aria-label', 'Keyframe ' + (i + 1) + ' löschen');
    remove.disabled = i === 0 || i === clip.matrix.length - 1;
    remove.onclick = () => {
      pause();
      try {
        clip = deleteKeyframe(clip, i);
        message.textContent = '';
        buildMatrix();
        render();
      } catch (err) {
        error(err);
      }
    };
    td.append(remove);
  });
  matrixRows.forEach((row, i) => row.classList.toggle('current', clip.matrix[i]?.[0] === time));
}

function tick(stamp: number) {
  if (!playing) return;
  if (lastStamp) {
    const delta = ((stamp - lastStamp) / 1000) * Number(speed.value);
    time += delta;
    if (time >= clip.duration) {
      if (clip.loop) time %= clip.duration;
      else {
        time = clip.duration;
        pause();
        render();
        return;
      }
    }
  }
  lastStamp = stamp;
  render();
  raf = requestAnimationFrame(tick);
}
play.onclick = () => {
  if (playing) {
    pause();
    return;
  }
  if (time >= clip.duration) time = 0;
  playing = true;
  lastStamp = 0;
  play.textContent = 'Pause';
  play.setAttribute('aria-label', 'Pause');
  raf = requestAnimationFrame(tick);
};
scrub.oninput = () => {
  pause();
  setTime(scrub.valueAsNumber);
};
selectJoint.onchange = () => chooseJoint(selectJoint.value);
contacts.onchange = render;
function setMode(next: ViewMode) {
  mode = next;
  el('mascot').setAttribute('aria-pressed', String(next === 'mascot'));
  el('skeleton').setAttribute('aria-pressed', String(next === 'skeleton'));
  render();
}
el('mascot').onclick = () => setMode('mascot');
el('skeleton').onclick = () => setMode('skeleton');
function setCamera(next: Camera) {
  camera = next;
  render();
}
yaw.oninput = () => setCamera({ ...camera, yaw: yaw.valueAsNumber });
pitch.oninput = () => setCamera({ ...camera, pitch: pitch.valueAsNumber });
el('front').onclick = () => setCamera({ yaw: 0, pitch: 0 });
el('side').onclick = () => setCamera({ yaw: 90, pitch: 0 });
el('top').onclick = () => setCamera({ yaw: 0, pitch: 90 });
let drag: { id: number; x: number; y: number; camera: Camera; moved: boolean } | undefined;
canvas.addEventListener('pointerdown', (e) => {
  if (drag || e.button !== 0) return;
  canvas.setPointerCapture(e.pointerId);
  drag = { id: e.pointerId, x: e.clientX, y: e.clientY, camera: { ...camera }, moved: false };
});
canvas.addEventListener('pointermove', (e) => {
  if (!drag || e.pointerId !== drag.id) return;
  const dx = e.clientX - drag.x,
    dy = e.clientY - drag.y;
  if (Math.hypot(dx, dy) > 4) drag.moved = true;
  if (drag.moved)
    setCamera({
      yaw: ((((drag.camera.yaw + dx * 0.6 + 180) % 360) + 360) % 360) - 180,
      pitch: Math.max(-25, Math.min(90, drag.camera.pitch + dy * 0.5)),
    });
});
canvas.addEventListener('pointerup', (e) => {
  if (!drag || e.pointerId !== drag.id) return;
  if (!drag.moved) {
    const rect = canvas.getBoundingClientRect(),
      hit = viewport.pick(e.clientX - rect.left, e.clientY - rect.top);
    if (hit) chooseJoint(hit);
  }
  drag = undefined;
});
canvas.addEventListener('pointercancel', () => {
  drag = undefined;
});
canvas.addEventListener('lostpointercapture', () => {
  drag = undefined;
});
new ResizeObserver(() => render()).observe(canvas);
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', render);

addRow.onclick = () => {
  pause();
  try {
    clip = insertKeyframe(clip, editTime());
    message.textContent = '';
    buildMatrix();
    render();
  } catch (err) {
    error(err);
  }
};
rootTrack.onchange = () => {
  if (rootTrack.value === '') return;
  pause();
  try {
    const track = rootTracks[Number(rootTrack.value)];
    const initial =
      track.kind === 'rootPosition' ? (clip.basePose?.root?.position?.[track.axis] ?? 0) : 0;
    clip = addTrack(clip, track, initial);
    message.textContent = '';
    buildMatrix();
    render();
  } catch (err) {
    error(err);
    rootTrack.value = '';
  }
};
loop.onchange = () => {
  pause();
  try {
    clip = defineMotion(rig, { ...definitionOf(clip), loop: loop.checked });
    message.textContent = '';
    buildMatrix();
    render();
  } catch (err) {
    error(err);
    loop.checked = clip.loop;
  }
};
function buildMoveSelector() {
  moveSelect.replaceChildren();
  for (const id of drafts.keys()) {
    const option = document.createElement('option');
    option.value = id;
    option.textContent = moveTitle(id);
    moveSelect.append(option);
  }
  moveSelect.value = clip.id;
}
function openMove(next: MotionClip) {
  pause();
  drafts.set(clip.id, clip);
  clip = next;
  drafts.set(next.id, next);
  time = 0;
  message.textContent = '';
  buildMoveSelector();
  buildJointFields();
  buildMatrix();
  render();
}
moveSelect.onchange = () => {
  const next = drafts.get(moveSelect.value);
  if (next) openMove(next);
};
el('reset').onclick = () => {
  const original = baselines.get(clip.id);
  if (original) openMove(original);
};
const file = el<HTMLInputElement>('file');
el('load').onclick = () => file.click();
file.onchange = async () => {
  const picked = file.files?.[0];
  file.value = '';
  if (!picked) return;
  pause();
  try {
    const data: MotionDefinition = JSON.parse(await picked.text());
    if (
      !data ||
      typeof data.id !== 'string' ||
      !Array.isArray(data.channels) ||
      !Array.isArray(data.matrix)
    )
      throw new Error('Die Datei enthält keine gültige Move-Definition.');
    const next = defineMotion(rig, data);
    if (!referenceIds.has(next.id)) baselines.set(next.id, next);
    openMove(next);
  } catch (err) {
    error(err);
  }
};
el('save').onclick = () => {
  const blob = new Blob([JSON.stringify(definitionOf(clip), null, 2) + '\n'], {
    type: 'application/json',
  });
  const url = URL.createObjectURL(blob),
    link = document.createElement('a');
  link.href = url;
  link.download = clip.id.replace(/[^a-zA-Z0-9_-]/g, '-') + '.json';
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
};

buildMoveSelector();
buildJointFields();
buildMatrix();
render();
