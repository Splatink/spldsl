export const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const icons = {
  usb: 'M12 21V3m-3 3 3-4 3 4M6 9v4l6 4m6-9v3l-6 3M5 8a1 1 0 1 0 2 0 1 1 0 1 0-2 0M17 6h2v2h-2zM10 20a2 2 0 1 0 4 0 2 2 0 1 0-4 0',
  power: 'M12 2v10m-5.5-7a9 9 0 1 0 11 0',
  sync: 'M3 11a9 9 0 0 1 15-6l3 3m0-5v5h-5m5 5a9 9 0 0 1-15 6l-3-3m0 5v-5h5',
  pause: 'M8 5v14M16 5v14',
  play: 'M6 4l13 8L6 20z',
  expand: 'M9 4H4v5m11-5h5v5M4 15v5h5m6 0h5v-5',
  speed: 'M3 18a10 10 0 1 1 18 0H3zm9-4 5-6m-6 6a1 1 0 1 0 2 0 1 1 0 1 0-2 0',
  mic: 'M9 5a3 3 0 0 1 6 0v7a3 3 0 0 1-6 0zM5 10v2a7 7 0 0 0 14 0v-2m-7 9v3m-3 0h6',
  file: 'M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8zm0 0v6h6M9 12v4m3-6v8m3-6v4',
  msg: 'M5 3h14a2 2 0 0 1 2 2v11a2 2 0 0 1-2 2H9l-6 4V5a2 2 0 0 1 2-2',
  send: 'M21 3 3 10l8 3 3 8zM11 13 21 3',
  clock: 'M12 7v5l3 2M2 12a10 10 0 1 0 20 0 10 10 0 1 0-20 0',
  close: 'M6 6l12 12M6 18 18 6',
  save: 'M12 3v12m-5-5 5 5 5-5M4 16v4h16v-4',
  stop: 'M5 5h14v14H5z',
};
const svg = (n: keyof typeof icons) =>
  '<svg viewBox="0 0 24 24" fill="' +
  (['play', 'stop'].includes(n) ? 'currentColor' : 'none') +
  '" stroke="currentColor" stroke-width="' +
  (n === 'pause' ? 3 : 1.85) +
  '" stroke-linecap="round" stroke-linejoin="round"><path d="' +
  icons[n] +
  '"/></svg>';
document
  .querySelectorAll<HTMLElement>('[data-icon]')
  .forEach((i) => (i.innerHTML = svg(i.dataset.icon as keyof typeof icons)));
export const icon = (n: keyof typeof icons) => '<i>' + svg(n) + '</i>';

const logs: string[] = [];
export function log(message: string) {
  const time = new Date().toTimeString().slice(0, 8);
  logs.push(time + ',"' + message.replaceAll('"', '""') + '"');
  const row = document.createElement('div'),
    stamp = document.createElement('time');
  stamp.textContent = time;
  row.append(stamp, message);
  $('history').prepend(row);
}
$('export').onclick = () => {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([['Time,Event', ...logs].join('\r\n')], { type: 'text/csv' }));
  a.download = 'spldsl-session.csv';
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
};
