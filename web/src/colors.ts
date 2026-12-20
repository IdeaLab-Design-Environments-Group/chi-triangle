import type { NetName } from './types';

// kiri's palette
export const NET_COLOR: Record<NetName, string> = { PWR: '#e8261f', GND: '#222222' };
export const IDLE_COLOR = '#9aa0a6';
export const BACKGROUND = '#f4f4f6';
export const TILE = '#dfe3e8';
export const CLOTH = '#5a5048';
export const HINGE = '#b08d57';
export const SEAM = '#8a8f98';
export const COPPER = '#be7a27';
export const MASK = '#ffa50a';
export const BATTERY = '#b8bcc2';
export const HOUSING = '#1d1f23';
export const HOUSING_FEMALE = '#34373d';
export const GOLD = '#d4a72c';
export const MAGNET = '#c9ccd1';

export function netColor(net: NetName | null): string {
  return net === null ? IDLE_COLOR : NET_COLOR[net];
}
