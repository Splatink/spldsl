import { SpeedTestState, type SpeedTestReport } from './codec';

export const TEST_MS = 12_000;
export const CHAT_MASK = 0x3ff; // 10-bit wire sequence space for chat

export function speedTestLabel(state: SpeedTestState, linked: boolean): string {
  switch (state) {
    case SpeedTestState.Running:
      return 'Testing wire';
    case SpeedTestState.Complete:
      return 'Complete';
    case SpeedTestState.Stopped:
      return 'Stopped';
    case SpeedTestState.LinkLost:
      return 'Link lost';
    case SpeedTestState.NoAcks:
      return 'No acknowledgments';
    default:
      return linked ? 'Ready' : 'Waiting for link';
  }
}

export function formatTestSpeed(report: SpeedTestReport): string {
  const tx = (report.bps / 1000).toFixed(1);
  if (report.rxBps !== undefined) {
    const rx = (report.rxBps / 1000).toFixed(1);
    return `TX ${tx} / RX ${rx} kbps`;
  }
  return tx + ' kbps';
}
