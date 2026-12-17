import type { Telemetry } from '@/store/types/telemetry';
import {
  CLOCK_BACKSTEP_MS,
  HISTORY_RETENTION_MS,
  MAX_EVENTS,
  SIDE_ORDER,
  STALL_MS,
} from './constants';
import { EventDetector } from './detect';
import { parseNumber, resolveFlatSide, resolveKeys } from './keys';
import type { ResolvedKeys } from './keys';
import type { DutyParts, FlywheelEvent, FlywheelSide } from './types';

export type SideSeries = {
  t: number[];
  target: number[];
  current: number[];
  duty: number[];
  /** duty composition (feed-forward + PID), NaN when the robot does not publish it */
  dutyKs: number[];
  dutyFf: number[];
  dutyP: number[];
  dutyI: number[];
};

export type FlywheelSummary = {
  target: number;
  current: number;
};

function emptySeries(): SideSeries {
  return {
    t: [],
    target: [],
    current: [],
    duty: [],
    dutyKs: [],
    dutyFf: [],
    dutyP: [],
    dutyI: [],
  };
}

/**
 * Owns the flywheel history and the per-side event detectors. One instance is
 * shared by every flywheel view (`flywheelEngine`), so each telemetry batch is
 * ingested exactly once no matter how many views are mounted.
 */
class FlywheelEngine {
  readonly series: Record<FlywheelSide, SideSeries> = {
    small: emptySeries(),
    big: emptySeries(),
  };

  /** last detected captions, shown as a hint in the UI */
  readonly keyHints: Record<FlywheelSide, ResolvedKeys> = { small: {}, big: {} };

  events: FlywheelEvent[] = [];

  lastT = Number.NaN;

  /** wall clock of the newest ingested packet (browser time, ms) */
  lastIngestWallMs = Number.NaN;

  private readonly detectors: Record<FlywheelSide, EventDetector>;

  private readonly listeners = new Set<() => void>();

  /** index of the first sample whose target left standstill (-1 = not yet) */
  private readonly activeIndex: Record<FlywheelSide, number> = { small: -1, big: -1 };

  /** side reported by a flat bench OpMode (null until one says so) */
  private flatSide: FlywheelSide | null = null;

  constructor() {
    this.detectors = {
      small: new EventDetector('small', (event) => this.pushEvent(event)),
      big: new EventDetector('big', (event) => this.pushEvent(event)),
    };
  }

  /** Ingests one telemetry batch (an array of packets, oldest first). */
  ingest(batch: Telemetry): void {
    if (batch.length === 0) {
      return;
    }
    let changed = false;
    for (const packet of batch) {
      const t = packet.timestamp;
      if (!Number.isFinite(t) || t <= 0) {
        continue;
      }
      if (Number.isFinite(this.lastT)) {
        if (t <= this.lastT) {
          if (this.lastT - t > CLOCK_BACKSTEP_MS) {
            // the robot clock restarted (new run / RC reboot): the old history
            // belongs to another run and would corrupt the time axis
            this.reset();
          } else {
            // duplicate or out of order packet -- would tilt the time axis
            continue;
          }
        }
      }
      const data = packet.data ?? {};
      // any packet keeps the stream "alive", even when it carries no flywheel key
      this.lastIngestWallMs = Date.now();
      const flatSide = resolveFlatSide(data);
      if (flatSide !== null && flatSide !== this.flatSide) {
        this.flatSide = flatSide;
      }
      // To save bandwidth the robot may skip flywheel captions on selected
      // frames. A side is only appended when its own captions are present:
      // appending a NaN row instead would make the curves dive to zero, and the
      // event detector would lose its frame clock.
      let appended = false;
      for (const side of SIDE_ORDER) {
        const keys = resolveKeys(data, side, this.flatSide);
        if (keys.target === undefined && keys.current === undefined) {
          continue;
        }
        const hint = this.keyHints[side];
        if (
          hint.target !== keys.target ||
          hint.current !== keys.current ||
          hint.duty !== keys.duty ||
          hint.dropEvents !== keys.dropEvents
        ) {
          this.keyHints[side] = keys;
        }
        const target = parseNumber(keys.target !== undefined ? data[keys.target] : undefined);
        const current = parseNumber(keys.current !== undefined ? data[keys.current] : undefined);
        const duty = parseNumber(keys.duty !== undefined ? data[keys.duty] : undefined);
        // 掉速计数器：通道不存在（detailed 未开）时 parseNumber 直接给 NaN，
        // 检测器与图表都按「没有真值」处理，不会报错也不会画线画歪。
        const dropEvents = parseNumber(
          keys.dropEvents !== undefined ? data[keys.dropEvents] : undefined,
        );
        const parts: DutyParts = {
          ks: parseNumber(keys.ks !== undefined ? data[keys.ks] : undefined),
          ff: parseNumber(keys.ff !== undefined ? data[keys.ff] : undefined),
          p: parseNumber(keys.p !== undefined ? data[keys.p] : undefined),
          i: parseNumber(keys.i !== undefined ? data[keys.i] : undefined),
        };
        if (!Number.isFinite(target) && !Number.isFinite(current)) {
          // captions are present but empty on this frame
          continue;
        }
        const series = this.series[side];
        series.t.push(t);
        series.target.push(target);
        series.current.push(current);
        series.duty.push(duty);
        series.dutyKs.push(parts.ks);
        series.dutyFf.push(parts.ff);
        series.dutyP.push(parts.p);
        series.dutyI.push(parts.i);
        if (this.activeIndex[side] < 0 && Number.isFinite(target) && target > 0) {
          this.activeIndex[side] = series.t.length - 1;
        }
        this.detectors[side].push(t, target, current, duty, parts, dropEvents);
        appended = true;
      }
      if (!appended) {
        continue;
      }
      this.lastT = t;
      changed = true;
    }
    if (!changed) {
      return;
    }
    this.pruneHistory();
    this.notify();
  }

  /** True when the telemetry stream has been silent for longer than STALL_MS. */
  isStalled(now = Date.now()): boolean {
    if (!Number.isFinite(this.lastIngestWallMs)) {
      return false;
    }
    return now - this.lastIngestWallMs > STALL_MS;
  }

  /** Wall clock of the newest ingested packet (NaN before the first packet). */
  lastIngestTime(): number {
    return this.lastIngestWallMs;
  }

  /** Drops the whole history (a new opmode run starts). */
  reset(): void {
    for (const side of SIDE_ORDER) {
      this.series[side] = emptySeries();
      this.detectors[side].reset();
      this.keyHints[side] = {};
      this.activeIndex[side] = -1;
    }
    this.events = [];
    this.lastT = Number.NaN;
    this.lastIngestWallMs = Number.NaN;
    this.flatSide = null;
    this.notify();
  }

  subscribe(listener: () => void): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  /** Last finite target/current values of one side (NaN when none yet). */
  latest(side: FlywheelSide): FlywheelSummary {
    const series = this.series[side];
    const last = series.t.length - 1;
    const floor = Math.max(0, last - 400);
    let target = Number.NaN;
    let current = Number.NaN;
    for (let i = last; i >= floor; i -= 1) {
      if (!Number.isFinite(target) && Number.isFinite(series.target[i])) {
        target = series.target[i];
      }
      if (!Number.isFinite(current) && Number.isFinite(series.current[i])) {
        current = series.current[i];
      }
      if (Number.isFinite(target) && Number.isFinite(current)) {
        break;
      }
    }
    return { target, current };
  }

  /** Index of the first sample where the flywheel target left standstill. */
  firstActiveIndex(side: FlywheelSide): number {
    const index = this.activeIndex[side];
    if (index < 0) {
      return 0;
    }
    return Math.min(index, Math.max(0, this.series[side].t.length - 1));
  }

  /** First timestamp where the flywheel target left standstill. */
  firstActiveT(side: FlywheelSide): number {
    const series = this.series[side];
    if (series.t.length === 0) {
      return Number.NaN;
    }
    return series.t[this.firstActiveIndex(side)];
  }

  private pushEvent(event: FlywheelEvent): void {
    // a multi-ball drop group is re-published every time another ball joins it
    // (and once more when the group closes), always under the same id: replace
    // the earlier version instead of stacking duplicates
    const existing = this.events.findIndex((item) => item.id === event.id);
    if (existing >= 0) {
      this.events[existing] = event;
      return;
    }
    this.events.push(event);
    if (this.events.length > MAX_EVENTS) {
      this.events.splice(0, this.events.length - MAX_EVENTS);
    }
  }

  private pruneHistory(): void {
    if (!Number.isFinite(this.lastT)) {
      return;
    }
    const cutoff = this.lastT - HISTORY_RETENTION_MS;
    for (const side of SIDE_ORDER) {
      const series = this.series[side];
      let count = 0;
      while (count < series.t.length && series.t[count] < cutoff) {
        count += 1;
      }
      if (count > 0) {
        series.t.splice(0, count);
        series.target.splice(0, count);
        series.current.splice(0, count);
        series.duty.splice(0, count);
        series.dutyKs.splice(0, count);
        series.dutyFf.splice(0, count);
        series.dutyP.splice(0, count);
        series.dutyI.splice(0, count);
        if (this.activeIndex[side] >= 0) {
          this.activeIndex[side] = Math.max(-1, this.activeIndex[side] - count);
        }
      }
    }
  }

  private notify(): void {
    for (const listener of this.listeners) {
      listener();
    }
  }
}

export const flywheelEngine = new FlywheelEngine();
