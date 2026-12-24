import { SpeedTestState, type SpeedTestReport } from './codec';

export const TEST_MS = 12_000;
export const CHAT_MASK = 0x3ff; // 10-bit wire sequence space for chat

export function speedTestLabel(state: SpeedTestState, linked: boolean): string {
  switch (state) {
    case SpeedTestState.Running:  return 'Testing wire';
    case SpeedTestState.Complete: return 'Complete';
    case SpeedTestState.Stopped:  return 'Stopped';
    case SpeedTestState.LinkLost: return 'Link lost';
    case SpeedTestState.NoAcks:   return 'No acknowledgments';
    default:                      return linked ? 'Ready' : 'Waiting for link';
  }
}

export function nextDialLimit(bps: number, currentLimit: number): number {
  let limit = Math.max(4000, currentLimit);
  while (bps > limit) limit *= 2;
  return limit;
}

export function formatDialSpeed(report?: SpeedTestReport): string {
  if (!report) return '—';
  return report.bps < 100 ? report.bps.toFixed(1) : Math.round(report.bps).toString();
}
