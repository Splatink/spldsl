import { $, icon } from './elements';
import type { StatsSnapshot } from '../protocol/codec';
let current: StatsSnapshot | undefined, capture: StatsSnapshot | undefined;
let zoom = false,
  paused = false;
const scale = $<HTMLSelectElement>('scale');
function label(id: string, title: string, n: Parameters<typeof icon>[0]) {
  const b = $(id);
  b.title = title;
  b.setAttribute('aria-label', title);
  b.innerHTML = icon(n);
}
export function renderDashboard(stats?: StatsSnapshot) {
  current = stats;
  if (!stats) paused = false;
  if (!paused) capture = stats;
  $('pause').toggleAttribute('disabled', !stats);
  $('vpp').textContent = capture ? (capture.signalVppMv / 1000).toFixed(3) + ' V' : '—';
  $('bias').textContent = capture ? (capture.dcOffsetMv / 1000).toFixed(3) + ' V' : '—';
  label('pause', paused ? 'Resume trace' : 'Pause trace', paused ? 'play' : 'pause');
  draw();
}
const tabs = document.querySelectorAll<HTMLButtonElement>('nav button');
tabs.forEach(
  (b) =>
    (b.onclick = () => {
      tabs.forEach((n) => {
        n.classList.toggle('selected', n === b);
        $(n.dataset.page!).hidden = n !== b;
        n.setAttribute('aria-current', n === b ? 'page' : 'false');
      });
      draw();
    }),
);
new ResizeObserver(draw).observe($('volts'));
document.fonts.ready.then(draw);
$('pause').onclick = () => {
  paused = !paused;
  renderDashboard(current);
};
$('expand').onclick = () => {
  zoom = !zoom;
  document.body.classList.toggle('zoom', zoom);
  label('expand', zoom ? 'Close expanded scope' : 'Expand scope', zoom ? 'close' : 'expand');
  document.querySelectorAll<HTMLElement>('header,.summary,aside,#tones').forEach((e) => (e.inert = zoom));
  draw();
};
document.addEventListener('keydown', (e) => {
  if (zoom && e.key === 'Escape') $('expand').click();
});
$('scale').onchange = draw;
for (let id of ['showSnr', 'showBits'])
  $(id).onclick = () => {
    let b = $(id),
      other = $(id === 'showSnr' ? 'showBits' : 'showSnr');
    if (other.ariaPressed === 'false') other.ariaPressed = 'true';
    b.ariaPressed = b.ariaPressed === 'true' ? 'false' : 'true';
    draw();
  };

const focus: Record<'volts' | 'bins', number | null> = { volts: null, bins: null };
function draw() {
  if ($('monitor').hidden) return;
  plot('volts');
  if (!zoom) plot('bins');
}
function plot(name: 'volts' | 'bins') {
  let wave = name === 'volts',
    wrap = $(name),
    c = wrap.querySelector('canvas')!,
    tip = wrap.querySelector('output')!,
    w = c.clientWidth,
    h = c.clientHeight;
  if (!w || !h) return;
  const d = window.devicePixelRatio || 1;
  if (c.width !== Math.round(w * d) || c.height !== Math.round(h * d)) {
    c.width = Math.round(w * d);
    c.height = Math.round(h * d);
  }
  let ctx = c.getContext('2d')!;
  ctx.setTransform(d, 0, 0, d, 0, 0);
  ctx.clearRect(0, 0, w, h);
  ctx.font = '12px DM, monospace';
  ctx.textBaseline = 'middle';
  const small = w < 530,
    x0 = wave ? 48 : 30,
    x1 = w - (wave ? (small ? 23 : 30) : 25),
    y0 = 10,
    y1 = h - 29,
    W = x1 - x0,
    H = y1 - y0,
    X = (t: number) => x0 + t * W,
    Y = (t: number) => y1 - H * t;
  const line = (x: number, y: number, r: number, s: number, color: string, lw = 1) => {
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(r, s);
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.stroke();
  };
  const text = (
    s: string | number,
    x: number,
    y: number,
    align: CanvasTextAlign = 'center',
    color = '#9eafc6',
  ) => {
    ctx.textAlign = align;
    ctx.fillStyle = color;
    ctx.fillText(String(s), x, y);
  };
  const count = +scale.value,
    showS = $('showSnr').ariaPressed === 'true',
    showB = $('showBits').ariaPressed === 'true';
  const dbStep = Math.max(6, Math.ceil(Math.max(...(current?.snrPerTone ?? [])) / 6));
  let nx = wave ? 8 : 32,
    ny = wave ? 4 : 6;
  for (let i = 0; i <= nx; i++) {
    let x = X(i / nx);
    line(x, y0, x, y1, wave || i % 4 === 0 ? '#2a384c' : '#1c293b');
    if (wave) {
      if (i < 8 && !small)
        for (let k = 1; k < 5; k++) line(X((i + k / 5) / 8), y0, X((i + k / 5) / 8), y1, '#192637');
      if (i % (small ? 4 : w < 710 ? 2 : 1) === 0) text(Math.round(((count - 1) * i) / nx), x, y1 + 19);
    } else if (i < 32 && (i % (small ? 8 : 4) === 0 || i === 31)) text('T' + i, X((i + 0.5) / 32), y1 + 19);
  }
  for (let i = 0; i <= ny; i++) {
    let y = Y(i / ny);
    line(x0, y, x1, y, '#2a384c');
    if (wave && i < ny)
      for (let k = 1; k < 4; k++) line(x0, Y((i + k / 4) / ny), x1, Y((i + k / 4) / ny), '#1b2839');
    if (wave) text(['0 V', '0.83', '1.65', '2.48', '3.3 V'][i], x0 - 10, y, 'right');
    else {
      if (showS) text(i * dbStep, x0 - 10, y, 'right', '#8dbbfa');
      if (showB) text(i, x1 + 10, y, 'left', '#ffbe79');
    }
  }
  tip.hidden = true;
  const data = wave ? capture : current;
  if (!data) {
    ctx.fillStyle = '#101a29d9';
    ctx.fillRect(x0, y0, W, H);
    text($('link').textContent || 'Offline', X(0.5), Y(0.5));
    return;
  }
  const t = focus[name] ?? 0;
  let idx, px, py, desc;
  if (wave) {
    const a = Array.from(data.scope.slice(0, count), (v) => (1 + v / 127) * 1.65);
    ctx.setLineDash([5, 5]);
    line(x0, Y(data.dcOffsetMv / 3300), x1, Y(data.dcOffsetMv / 3300), '#9dabbf');
    ctx.setLineDash([]);
    ctx.beginPath();
    a.forEach((v, i) => ctx.lineTo(X(i / (a.length - 1)), Y(v / 3.3)));
    ctx.lineWidth = 1.85;
    ctx.strokeStyle = '#52f1cd';
    ctx.lineJoin = 'round';
    ctx.shadowColor = '#12e6b476';
    ctx.shadowBlur = 6;
    ctx.stroke();
    ctx.shadowBlur = 0;
    idx = Math.round(t * (a.length - 1));
    px = X(idx / (a.length - 1));
    py = Y(a[idx] / 3.3);
    desc = 'Sample ' + idx + '   ' + a[idx].toFixed(3) + ' V';
  } else {
    const sn = data.snrPerTone,
      bits = data.bitsPerTone;
    let bw = W / 32,
      grad = ctx.createLinearGradient(0, y0, 0, y1);
    grad.addColorStop(0, '#83bdff');
    grad.addColorStop(1, '#4388ee');
    if (showS)
      sn.forEach((s, i) => {
        if (s <= 0) return;
        ctx.fillStyle = bits[i] ? grad : '#50647e';
        ctx.beginPath();
        ctx.roundRect(X((i + 0.1) / 32), Y(s / (6 * dbStep)), bw * 0.8, (H * s) / (6 * dbStep), [2, 2, 0, 0]);
        ctx.fill();
      });
    if (showB) {
      ctx.strokeStyle = '#ffb361';
      ctx.lineWidth = 2;
      ctx.beginPath();
      bits.forEach((v, i) => {
        let x = X(i / 32),
          y = Y(v / 6);
        ctx.lineTo(x, y);
        ctx.lineTo(x + bw, y);
      });
      ctx.stroke();
      bits.forEach((v, i) => {
        if (!v) return;
        ctx.fillStyle = '#ffb361';
        ctx.beginPath();
        ctx.arc(X((i + 0.5) / 32), Y(v / 6), small ? 2 : 3, 0, Math.PI * 2);
        ctx.fill();
      });
    }
    idx = Math.min(31, Math.floor(t * 32));
    px = X((idx + 0.5) / 32);
    py = Y(showS ? sn[idx] / (6 * dbStep) : bits[idx] / 6);
    desc =
      'T' +
      idx +
      ' · ' +
      ((idx * 250) / 64).toFixed(2) +
      ' kHz\n' +
      sn[idx].toFixed(1) +
      ' dB · ' +
      (idx === 8 || idx === 24 ? 'Pilot' : bits[idx] + ' bits');
  }
  if (focus[name] !== null) {
    line(px, y0, px, y1, '#ffffff90');
    ctx.beginPath();
    ctx.arc(px, py, 4, 0, Math.PI * 2);
    ctx.fillStyle = 'white';
    ctx.fill();
    tip.textContent = desc;
    tip.hidden = false;
    tip.style.top = '12px';
    tip.style.left =
      Math.max(0, Math.min(w - tip.offsetWidth, px > w * 0.56 ? px - tip.offsetWidth - 12 : px + 12)) + 'px';
  }
  c.onpointermove = c.onpointerdown = (e) => {
    focus[name] = Math.min(1, Math.max(0, (e.clientX - c.getBoundingClientRect().left - x0) / W));
    plot(name);
  };
  c.onpointerleave = c.onblur = () => {
    focus[name] = null;
    plot(name);
  };
  c.onkeydown = (e) => {
    if (e.key === 'Escape') return c.blur();
    if (!['ArrowLeft', 'ArrowRight'].includes(e.key)) return;
    e.preventDefault();
    focus[name] = Math.min(
      1,
      Math.max(0, (focus[name] ?? 0.5) + (e.key === 'ArrowRight' ? 1 : -1) / (wave ? count - 1 : 32)),
    );
    plot(name);
  };
}
