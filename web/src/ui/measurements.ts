import { $ } from './elements';
import { renderDashboard } from './dashboard';
import type { StatsSnapshot } from '../protocol/codec';

function reading(value: number | null | undefined, digits: number, unit: string) {
  return value == null || !Number.isFinite(value) ? '—' : value.toFixed(digits) + ' ' + unit;
}

export function renderMeasurements(s?: StatsSnapshot) {
  const attempts = s && s.rxFramesTotal + s.crcErrorsTotal;
  const errors = s && attempts ? (100 * s.crcErrorsTotal) / attempts : null;
  const modulation = ['Off', 'BPSK', 'QPSK', '', '16-QAM', '', '64-QAM'][s?.maxModBits ?? -1] || '—';
  const tx = s ? s.txBitrateBps / 1000 : null,
    rx = s ? s.rxBitrateBps / 1000 : null;
  function summary(id: string, value: number | null | undefined, digits: number, unit: string) {
    const field = $(id);
    field.textContent = '—';
    if (value == null || !Number.isFinite(value)) return;
    const small = document.createElement('small');
    small.textContent = unit;
    field.replaceChildren(value.toFixed(digits) + ' ', small);
  }
  summary('snr', s?.snrDb, 1, 'dB');
  summary('tx', tx, 1, 'kbps');
  summary('rx', rx, 1, 'kbps');
  summary('rtt', s?.rttMs, 0, 'ms');
  summary('err', errors, 2, '%');
  $('packets').textContent = s
    ? s.txFramesTotal.toLocaleString() + ' sent / ' + s.rxFramesTotal.toLocaleString() + ' received'
    : '— sent / — received';
  $('tonesLabel').textContent = s ? s.activeTones + ' data tones' : '— data tones';
  document.querySelector('.dotsep')!.textContent = modulation + ' max';
  const groups = {
    'Physical layer': {
      'Peak-to-peak': reading(s?.signalVppMv, 0, 'mV'),
      'Line DC bias': reading(s?.dcOffsetMv, 0, 'mV'),
      'Edge rise time': reading(s?.rcRiseTimeUs, 1, 'µs'),
      'Clock drift': reading(s?.clockDriftPpm, 1, 'ppm'),
      'Est. attenuation': reading(s?.attenuationDb, 1, 'dB'),
      'Preamble noise': reading(s?.preambleNoiseMv, 1, 'mV RMS'),
      'Quiet floor': reading(s?.noiseFloorDb, 1, 'dBFS'),
      'Signal-to-noise': reading(s?.snrDb, 1, 'dB'),
    },
    'Modulation & timing': {
      'Data tones': s?.activeTones ?? '—',
      'Max. modulation': modulation,
      'Raw TX': reading(tx, 1, 'kbps'),
      'Raw RX': reading(rx, 1, 'kbps'),
      'TX duration': reading(s?.txDurationUs == null ? null : s.txDurationUs / 1000, 2, 'ms'),
      'RX demodulation': reading(s?.demodUs == null ? null : s.demodUs / 1000, 2, 'ms'),
    },
    Transport: {
      'Payload rate': $('livePayload').textContent,
      'Round trip': reading(s?.rttMs, 0, 'ms'),
      'FEC bits': s?.fecCorrectedTotal ?? '—',
      'RX errors': s?.crcErrorsTotal ?? '—',
      'RX error rate': reading(errors, 2, '%'),
    },
  };
  const fragment = document.createDocumentFragment();
  for (const [title, entries] of Object.entries(groups)) {
    const heading = document.createElement('h3');
    heading.textContent = title;
    fragment.append(heading);
    for (const [key, value] of Object.entries(entries)) {
      const row = document.createElement('div'),
        b = document.createElement('b');
      b.textContent = String(value);
      row.append(key, b);
      fragment.append(row);
    }
  }
  $('readings').replaceChildren(fragment);
  renderDashboard(s);
}
