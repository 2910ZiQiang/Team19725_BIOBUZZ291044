import { DROP_EVENTS_KEYS, FLAT_DUTY_KEYS, FLAT_KEYS, FLAT_SIDE_HINT_KEYS, KEY_CANDIDATES } from './constants';
import type { FlywheelSide } from './types';

export type ResolvedKeys = {
  target?: string;
  current?: string;
  duty?: string;
  ks?: string;
  ff?: string;
  p?: string;
  i?: string;
  /** 掉速次数计数器（机器人端真值，可能整条通道都不存在） */
  dropEvents?: string;
};

/** Returns the first candidate caption that is actually present in a packet. */
function firstPresent(data: { [key: string]: string }, candidates: string[]): string | undefined {
  for (const key of candidates) {
    if (data[key] !== undefined) {
      return key;
    }
  }
  return undefined;
}

/**
 * Single motor bench OpModes publish flat captions (`target`, `velocity`, ...).
 * They can state which flywheel they drive; read that here.
 */
export function resolveFlatSide(data: { [key: string]: string }): FlywheelSide | null {
  for (const key of FLAT_SIDE_HINT_KEYS) {
    const raw = data[key];
    if (raw === undefined) {
      continue;
    }
    const value = raw.trim().toUpperCase();
    if (value === 'SMALL') {
      return 'small';
    }
    if (value === 'BIG') {
      return 'big';
    }
  }
  return null;
}

/**
 * Resolves the telemetry captions of one flywheel from a telemetry packet.
 * Device specific captions win; flat bench captions (`target`/`velocity`) are
 * claimed by the side reported in telemetry and, without such a hint, by the
 * big flywheel.
 */
export function resolveKeys(
  data: { [key: string]: string },
  side: FlywheelSide,
  flatSide: FlywheelSide | null = null,
): ResolvedKeys {
  const candidates = KEY_CANDIDATES[side];
  const device: ResolvedKeys = {
    target: firstPresent(data, candidates.target),
    current: firstPresent(data, candidates.current),
    duty: firstPresent(data, candidates.duty),
    ks: firstPresent(data, candidates.ks),
    ff: firstPresent(data, candidates.ff),
    p: firstPresent(data, candidates.p),
    i: firstPresent(data, candidates.i),
    // 只有设备键这条路有掉速计数器；它可能整条缺失（detailed 未开），此时为 undefined
    dropEvents: firstPresent(data, DROP_EVENTS_KEYS[side]),
  };
  if (device.target !== undefined || device.current !== undefined) {
    return device;
  }
  if (FLAT_KEYS.target in data || FLAT_KEYS.current in data) {
    if (flatSide !== null && flatSide !== side) {
      return {};
    }
    return {
      target: FLAT_KEYS.target in data ? FLAT_KEYS.target : undefined,
      current: FLAT_KEYS.current in data ? FLAT_KEYS.current : undefined,
      duty: FLAT_KEYS.duty in data ? FLAT_KEYS.duty : undefined,
      ks: FLAT_DUTY_KEYS.ks in data ? FLAT_DUTY_KEYS.ks : undefined,
      ff: FLAT_DUTY_KEYS.ff in data ? FLAT_DUTY_KEYS.ff : undefined,
      p: FLAT_DUTY_KEYS.p in data ? FLAT_DUTY_KEYS.p : undefined,
      i: FLAT_DUTY_KEYS.i in data ? FLAT_DUTY_KEYS.i : undefined,
    };
  }
  return device;
}

/** Parses a dashboard telemetry value (always a string) into a number. */
export function parseNumber(raw?: string): number {
  if (raw === undefined) {
    return Number.NaN;
  }
  const value = parseFloat(raw);
  return Number.isFinite(value) ? value : Number.NaN;
}

export function describeKeys(keys: ResolvedKeys): string {
  const parts: string[] = [];
  if (keys.target) {
    parts.push(`目标「${keys.target}」`);
  }
  if (keys.current) {
    parts.push(`当前「${keys.current}」`);
  }
  return parts.length > 0 ? parts.join(' / ') : '未检测到飞轮键';
}
