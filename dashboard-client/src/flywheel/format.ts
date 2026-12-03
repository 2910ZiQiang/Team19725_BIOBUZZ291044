import type { FlywheelEventKind } from './types';

export const EVENT_KIND_LABEL: Record<FlywheelEventKind, string> = {
  'spinup-start': '起速 0 → 运转',
  'spinup-step': '起速 提速',
  drop: '掉速 / 回速',
};

function pad(value: number, width = 2): string {
  return `${value}`.padStart(width, '0');
}

/** velocity in tick/s, truncated for the compact headings */
export function formatVelocity(value: number): string {
  return Number.isFinite(value) ? `${value.toFixed(0)}` : '—';
}

/** absolute wall clock with milliseconds */
export function formatClock(t: number): string {
  if (!Number.isFinite(t)) {
    return '--:--:--';
  }
  const date = new Date(t);
  return `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}.${pad(date.getMilliseconds(), 3)}`;
}

/** absolute wall clock without milliseconds (compact status lines) */
export function formatClockShort(t: number): string {
  if (!Number.isFinite(t)) {
    return '--:--:--';
  }
  const date = new Date(t);
  return `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
}

/** relative duration, e.g. "1.234 s" or "2m3.4s" */
export function formatElapsed(ms: number): string {
  if (!Number.isFinite(ms)) {
    return '—';
  }
  const totalSeconds = ms / 1000;
  if (totalSeconds < 60) {
    return `${totalSeconds.toFixed(3)} s`;
  }
  const minutes = Math.floor(totalSeconds / 60);
  const seconds = totalSeconds - minutes * 60;
  return `${minutes}m${seconds.toFixed(1)}s`;
}
