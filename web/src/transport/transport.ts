export interface ModemTransport {
  readonly isConnected: boolean;
  readonly deviceName: string;
  connect(): Promise<void>;
  disconnect(): Promise<void>;
  writeTx(data: Uint8Array): Promise<boolean>;
  onRxData: ((data: Uint8Array) => void) | null;
  onStatsData: ((data: Uint8Array) => void) | null;
  onDisconnect: (() => void) | null;
}
