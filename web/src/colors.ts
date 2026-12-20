import type { NetName } from './types';

export const NET_COLOR: Record<NetName, string> = { PWR: '#d62728', GND: '#1f5fd6' };
export const IDLE_COLOR = '#999999';

export function netColor(net: NetName | null): string {
  return net === null ? IDLE_COLOR : NET_COLOR[net];
}
