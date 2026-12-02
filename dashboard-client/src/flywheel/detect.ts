import {
  ARM_FRAMES,
  ARM_MIN_MS,
  DROP_DELTA_ABS,
  DROP_DELTA_FRAC,
  MIN_TARGET,
  OVERSHOOT_WINDOW_MS,
  POST_MS,
  PRE_MS,
  RECOVER_FRAMES,
  SAMPLES_RETENTION_MS,
  SETTLE_FRAMES,
  SPINUP_POST_MS,
  SPINUP_TIMEOUT_MS,
  STEP_THRESHOLD,
  TARGET_BAND,
  TARGET_QUANT_STEP,
} from './constants';
import type { FlywheelEvent, FlywheelSide, Sample } from './types';

type SpinupState = {
  startT: number;
  from: number;
  to: number;
  settleRun: number;
};

type DropState = {
  startT: number;
  target: number;
  band: number;
  delta: number;
  vmin: number;
  recoverRun: number;
};

type PendingEvent = {
  event: FlywheelEvent;
  /** no more samples are collected once the clock passes this (ms) */
  closeAt: number;
  lastT: number;
};

/** |target - current| <= band is the "at speed" condition of a segment. */
function bandOf(target: number): number {
  return Math.max(TARGET_BAND * target, TARGET_QUANT_STEP);
}

/** Drop trigger threshold, same shape as analyze_launch_events.py. */
function deltaOf(target: number): number {
  return Math.max(DROP_DELTA_ABS, DROP_DELTA_FRAC * target);
}

/**
 * Client side port of tools/tuning/analyze_launch_events.py plus a spin-up
 * detector (a large upward target step). One detector per flywheel; the engine
 * feeds it one sample per telemetry packet (~20 ms resolution).
 */
export class EventDetector {
  private readonly side: FlywheelSide;

  private readonly onEvent: (event: FlywheelEvent) => void;

  /** short ring buffer used to pre-fill an event zoom window (ms in t) */
  private samples: Sample[] = [];

  /** events whose post window is still being collected */
  private pending: PendingEvent[] = [];

  private started = false;

  private segTarget = Number.NaN;

  private segStartT = Number.NaN;

  private spinup: SpinupState | null = null;

  private drop: DropState | null = null;

  /** true once the current constant target segment is settled (drop may fire) */
  private armed = false;

  /** consecutive frames inside 2x band while arming */
  private inBandRun = 0;

  private counter = 0;

  constructor(side: FlywheelSide, onEvent: (event: FlywheelEvent) => void) {
    this.side = side;
    this.onEvent = onEvent;
  }

  /** Clears every piece of state; a new opmode run starts from a blank page. */
  reset(): void {
    this.samples = [];
    this.pending = [];
    this.started = false;
    this.segTarget = Number.NaN;
    this.segStartT = Number.NaN;
    this.spinup = null;
    this.drop = null;
    this.armed = false;
    this.inBandRun = 0;
  }

  /** Feeds one telemetry sample; samples with missing values are ignored. */
  push(t: number, target: number, current: number, duty: number): void {
    if (!Number.isFinite(t) || !Number.isFinite(target) || !Number.isFinite(current)) {
      return;
    }
    const sample: Sample = {
      t,
      target,
      current,
      duty: Number.isFinite(duty) ? duty : Number.NaN,
    };
    this.samples.push(sample);
    this.prune(t);
    this.appendToPending(sample);
    this.finishPending(t);

    if (!this.started) {
      this.started = true;
      this.segTarget = target;
      this.segStartT = t;
      if (target >= MIN_TARGET) {
        // the run may already be streaming at speed -- still counts as spin-up
        this.beginSpinup(t, 0, target);
      }
      return;
    }

    if (target !== this.segTarget) {
      this.onTargetChange(t, target);
      return;
    }

    this.track(t, target, current);
  }

  private onTargetChange(t: number, target: number): void {
    const previous = this.segTarget;

    // a new target always invalidates a drop that is still in progress
    this.drop = null;

    if (this.spinup && target >= previous) {
      // the spin-up target was raised again -> same spin-up event, new target
      this.spinup.to = target;
      this.spinup.settleRun = 0;
    } else if (this.spinup) {
      this.finishSpinup(t, false);
    }

    this.segTarget = target;
    this.segStartT = t;
    this.armed = false;
    this.inBandRun = 0;

    if (this.spinup === null && target >= MIN_TARGET && target - previous >= STEP_THRESHOLD) {
      this.beginSpinup(t, previous, target);
    }
  }

  private track(t: number, target: number, current: number): void {
    const band = bandOf(target);
    const delta = deltaOf(target);
    const error = target - current;

    if (this.spinup) {
      if (Math.abs(error) <= band) {
        this.spinup.settleRun += 1;
      } else {
        this.spinup.settleRun = 0;
      }
      if (this.spinup.settleRun >= SETTLE_FRAMES) {
        this.finishSpinup(t, true);
      } else if (t - this.spinup.startT >= SPINUP_TIMEOUT_MS) {
        this.finishSpinup(t, false);
      }
    }

    if (target < MIN_TARGET) {
      this.armed = false;
      this.inBandRun = 0;
      return;
    }

    if (this.drop === null) {
      if (Math.abs(error) <= 2 * band) {
        this.inBandRun += 1;
      } else {
        this.inBandRun = 0;
      }
      if (!this.armed && this.inBandRun >= ARM_FRAMES && t - this.segStartT >= ARM_MIN_MS) {
        this.armed = true;
      }
      if (!this.armed || this.spinup !== null) {
        return;
      }
      if (error > delta) {
        this.beginDrop(t, target, current, band, delta);
      }
      return;
    }

    // drop in progress: track the bottom and wait for the recovery band
    this.drop.vmin = Math.min(this.drop.vmin, current);
    if (Math.abs(error) <= band) {
      this.drop.recoverRun += 1;
    } else {
      this.drop.recoverRun = 0;
    }
    if (this.drop.recoverRun >= RECOVER_FRAMES) {
      this.finishDrop(t);
    }
  }

  private beginSpinup(t: number, from: number, to: number): void {
    this.spinup = { startT: t, from, to, settleRun: 0 };
  }

  private finishSpinup(t: number, settled: boolean): void {
    const spinup = this.spinup;
    if (spinup === null) {
      return;
    }
    this.spinup = null;
    const event = this.createEvent({
      kind: spinup.from < MIN_TARGET ? 'spinup-start' : 'spinup-step',
      tStart: spinup.startT,
      tEnd: t,
      target: spinup.to,
      fromTarget: spinup.from,
      band: bandOf(spinup.to),
      settledMs: settled ? t - spinup.startT : Number.NaN,
    });
    this.enqueue(event, PRE_MS, t + SPINUP_POST_MS);
  }

  private beginDrop(t: number, target: number, current: number, band: number, delta: number): void {
    this.drop = {
      startT: t,
      target,
      band,
      delta,
      vmin: current,
      recoverRun: 0,
    };
  }

  private finishDrop(t: number): void {
    const drop = this.drop;
    if (drop === null) {
      return;
    }
    this.drop = null;
    this.armed = false;
    this.inBandRun = 0;
    const event = this.createEvent({
      kind: 'drop',
      tStart: drop.startT,
      tEnd: t,
      target: drop.target,
      band: drop.band,
      delta: drop.delta,
      vmin: drop.vmin,
      depth: drop.target - drop.vmin,
      recoveryMs: t - drop.startT,
    });
    this.enqueue(event, PRE_MS, t + POST_MS);
  }

  private createEvent(
    partial: Partial<FlywheelEvent> & Pick<FlywheelEvent, 'kind' | 'tStart' | 'tEnd' | 'target' | 'band'>,
  ): FlywheelEvent {
    const kind = partial.kind;
    const time = Math.round(partial.tStart);
    this.counter += 1;
    return {
      id: `${this.side}-${kind}-${time}-${this.counter}`,
      side: this.side,
      kind,
      tStart: partial.tStart,
      tEnd: partial.tEnd,
      target: partial.target,
      fromTarget: Number.isNaN(partial.fromTarget) ? Number.NaN : (partial.fromTarget as number),
      band: partial.band,
      delta: Number.isNaN(partial.delta) ? Number.NaN : (partial.delta as number),
      vmin: Number.isNaN(partial.vmin) ? Number.NaN : (partial.vmin as number),
      depth: Number.isNaN(partial.depth) ? Number.NaN : (partial.depth as number),
      recoveryMs: Number.isNaN(partial.recoveryMs) ? Number.NaN : (partial.recoveryMs as number),
      settledMs: Number.isNaN(partial.settledMs) ? Number.NaN : (partial.settledMs as number),
      dutyPeak: Number.NaN,
      overshoot: Number.NaN,
      samples: [],
      complete: false,
    };
  }

  private enqueue(event: FlywheelEvent, preMs: number, closeAt: number): void {
    const from = event.tStart - preMs;
    const samples = this.samples.filter((sample) => sample.t >= from);
    event.samples = samples;
    this.pending.push({
      event,
      closeAt,
      lastT: samples.length > 0 ? samples[samples.length - 1].t : Number.NaN,
    });
  }

  private appendToPending(sample: Sample): void {
    if (this.pending.length === 0) {
      return;
    }
    const remaining: PendingEvent[] = [];
    for (const item of this.pending) {
      if (sample.t <= item.lastT) {
        remaining.push(item);
        continue;
      }
      if (sample.target !== item.event.target) {
        // the target moved on: close the card on the samples of its own segment
        this.finalize(item.event);
        continue;
      }
      item.lastT = sample.t;
      if (sample.t <= item.closeAt) {
        item.event.samples.push(sample);
      }
      remaining.push(item);
    }
    this.pending = remaining;
  }

  private finishPending(t: number): void {
    if (this.pending.length === 0) {
      return;
    }
    const remaining: PendingEvent[] = [];
    for (const item of this.pending) {
      if (t > item.closeAt) {
        this.finalize(item.event);
      } else {
        remaining.push(item);
      }
    }
    this.pending = remaining;
  }

  private finalize(event: FlywheelEvent): void {
    let dutyPeak = Number.NaN;
    let overshoot = Number.NaN;
    for (const sample of event.samples) {
      if (Number.isFinite(sample.duty)) {
        dutyPeak = Number.isFinite(dutyPeak) ? Math.max(dutyPeak, sample.duty) : sample.duty;
      }
      if (event.kind === 'drop' && sample.t >= event.tEnd && sample.t <= event.tEnd + OVERSHOOT_WINDOW_MS) {
        const over = sample.current - event.target;
        overshoot = Number.isFinite(overshoot) ? Math.max(overshoot, over) : over;
      }
    }
    event.dutyPeak = dutyPeak;
    event.overshoot = overshoot;
    event.complete = true;
    this.onEvent(event);
  }

  private prune(t: number): void {
    const cutoff = t - SAMPLES_RETENTION_MS;
    let count = 0;
    while (count < this.samples.length && this.samples[count].t < cutoff) {
      count += 1;
    }
    if (count > 0) {
      this.samples.splice(0, count);
    }
  }
}
