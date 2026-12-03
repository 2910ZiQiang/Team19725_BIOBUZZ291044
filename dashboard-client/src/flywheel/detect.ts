import {
  ARM_MIN_MS,
  ARM_MS,
  BALL_DROP_DELTA,
  DROP_DELTA_ABS,
  DROP_DELTA_FRAC,
  DROP_GROUP_GAP_MS,
  MIN_TARGET,
  OVERSHOOT_WINDOW_MS,
  PEAK_BAND,
  POST_MS,
  PRE_MS,
  RECOVER_PACKETS,
  SAMPLES_RETENTION_MS,
  SAMPLE_GAP_MS,
  SAMPLE_PERIOD_MS,
  SETTLE_MS,
  SPINUP_POST_MS,
  SPINUP_TIMEOUT_MS,
  STEP_THRESHOLD,
  TARGET_BAND,
  TARGET_QUANT_STEP,
} from './constants';
import type { DutyParts, FlywheelBall, FlywheelEvent, FlywheelSide, Sample } from './types';

type SpinupState = {
  startT: number;
  from: number;
  to: number;
  /** start of the current run inside the band (NaN = not inside) */
  settleFrom: number;
};

/** One ball of a drop group; `tEnd` is NaN while the dip is still in progress. */
type BallState = {
  tStart: number;
  tEnd: number;
  vmin: number;
  vminT: number;
};

/**
 * A drop event may hold several balls: shots fired faster than the wheel can
 * recover produce one dip per ball, and a dip that follows the previous one
 * within DROP_GROUP_GAP_MS belongs to the same card (one chart, one colour per
 * ball).
 */
type DropGroup = {
  id: string;
  target: number;
  band: number;
  delta: number;
  tStart: number;
  balls: BallState[];
  /** highest velocity seen since the last ball recovered (the point a new dip starts from) */
  reboundPeak: number;
  reboundT: number;
  /** consecutive received packets inside the band (RECOVER_PACKETS ends a ball) */
  inBandRun: number;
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
 *
 * A drop is recovered once RECOVER_PACKETS consecutive received packets are
 * back inside the band -- the wheel never keeps falling while it is at speed,
 * so a second dip that starts right after the recovery is a second ball of the
 * same event, not a new event.
 */
export class EventDetector {
  private readonly side: FlywheelSide;

  private readonly onEvent: (event: FlywheelEvent) => void;

  /** short ring buffer used to pre-fill an event zoom window (ms in t) */
  private samples: Sample[] = [];

  /** spin-up events whose post window is still being collected */
  private pending: PendingEvent[] = [];

  private started = false;

  private segTarget = Number.NaN;

  private segStartT = Number.NaN;

  private spinup: SpinupState | null = null;

  private group: DropGroup | null = null;

  /** true once the current constant target segment is settled (drop may fire) */
  private armed = false;

  /** start of the current run inside 2x band while arming (NaN = not inside) */
  private inBandFrom = Number.NaN;

  /** timestamp of the last accepted sample (holes longer than SAMPLE_GAP_MS break a dwell run) */
  private lastSampleT = Number.NaN;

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
    this.group = null;
    this.armed = false;
    this.inBandFrom = Number.NaN;
    this.lastSampleT = Number.NaN;
  }

  /** Feeds one telemetry sample; samples with missing values are ignored. */
  push(t: number, target: number, current: number, duty: number, parts?: DutyParts): void {
    if (!Number.isFinite(t) || !Number.isFinite(target) || !Number.isFinite(current)) {
      return;
    }
    // A hole in the stream (dropped captions / lost packets) must not be
    // counted as time spent inside a band, otherwise a long gap would settle a
    // spin-up that never actually settled.
    if (Number.isFinite(this.lastSampleT) && t - this.lastSampleT > SAMPLE_GAP_MS) {
      this.inBandFrom = Number.NaN;
      if (this.spinup) {
        this.spinup.settleFrom = Number.NaN;
      }
      if (this.group) {
        this.group.inBandRun = 0;
      }
    }
    this.lastSampleT = t;
    const sample: Sample = {
      t,
      target,
      current,
      duty: Number.isFinite(duty) ? duty : Number.NaN,
      dutyKs: parts !== undefined && Number.isFinite(parts.ks) ? parts.ks : Number.NaN,
      dutyFf: parts !== undefined && Number.isFinite(parts.ff) ? parts.ff : Number.NaN,
      dutyP: parts !== undefined && Number.isFinite(parts.p) ? parts.p : Number.NaN,
      dutyI: parts !== undefined && Number.isFinite(parts.i) ? parts.i : Number.NaN,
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

    // a new target always closes a drop group: its balls belong to the old segment
    if (this.group !== null) {
      this.emitDrop();
      this.group = null;
    }

    if (this.spinup && target >= previous) {
      // the spin-up target was raised again -> same spin-up event, new target
      this.spinup.to = target;
      this.spinup.settleFrom = Number.NaN;
    } else if (this.spinup) {
      this.finishSpinup(t, false);
    }

    this.segTarget = target;
    this.segStartT = t;
    this.armed = false;
    this.inBandFrom = Number.NaN;

    if (this.spinup === null && target >= MIN_TARGET && target - previous >= STEP_THRESHOLD) {
      this.beginSpinup(t, previous, target);
    }
  }

  private track(t: number, target: number, current: number): void {
    const band = bandOf(target);
    const delta = deltaOf(target);
    const error = target - current;

    if (this.spinup) {
      // dwell is measured in TIME: a skipped caption must not make the
      // "N consecutive frames" condition impossible to reach
      if (Math.abs(error) <= band) {
        if (!Number.isFinite(this.spinup.settleFrom)) {
          this.spinup.settleFrom = t;
        }
      } else {
        this.spinup.settleFrom = Number.NaN;
      }
      if (Number.isFinite(this.spinup.settleFrom) && t - this.spinup.settleFrom >= SETTLE_MS) {
        this.finishSpinup(t, true);
      } else if (t - this.spinup.startT >= SPINUP_TIMEOUT_MS) {
        this.finishSpinup(t, false);
      }
    }

    if (this.group !== null) {
      this.trackDrop(t, current);
      return;
    }

    if (target < MIN_TARGET) {
      this.armed = false;
      this.inBandFrom = Number.NaN;
      return;
    }

    if (Math.abs(error) <= 2 * band) {
      if (!Number.isFinite(this.inBandFrom)) {
        this.inBandFrom = t;
      }
    } else {
      this.inBandFrom = Number.NaN;
    }
    if (
      !this.armed &&
      Number.isFinite(this.inBandFrom) &&
      t - this.inBandFrom >= ARM_MS &&
      t - this.segStartT >= ARM_MIN_MS
    ) {
      this.armed = true;
    }
    if (!this.armed || this.spinup !== null) {
      return;
    }
    if (error > delta) {
      this.beginDrop(t, target, current, band, delta);
    }
  }

  private trackDrop(t: number, current: number): void {
    const group = this.group;
    if (group === null) {
      return;
    }
    const last = group.balls[group.balls.length - 1];
    const error = group.target - current;

    if (!Number.isFinite(last.tEnd)) {
      // this ball is still falling / recovering
      if (current < last.vmin) {
        last.vmin = current;
        last.vminT = t;
      }
      if (Math.abs(error) <= group.band) {
        group.inBandRun += 1;
      } else {
        group.inBandRun = 0;
      }
      if (group.inBandRun >= RECOVER_PACKETS) {
        last.tEnd = t;
        group.inBandRun = 0;
        group.reboundPeak = current;
        group.reboundT = t;
        // publish at once: the operator wants to see the dip immediately, and
        // the card is replaced if another ball joins the group
        this.emitDrop();
      }
      return;
    }

    // the ball recovered: watch the rebound for the next shot
    if (current > group.reboundPeak) {
      group.reboundPeak = current;
      group.reboundT = t;
    }
    if (group.reboundPeak - current >= BALL_DROP_DELTA) {
      group.balls.push({ tStart: group.reboundT, tEnd: Number.NaN, vmin: current, vminT: t });
      group.inBandRun = 0;
      return;
    }
    if (t - last.tEnd > DROP_GROUP_GAP_MS) {
      this.emitDrop();
      this.group = null;
      this.armed = false;
      this.inBandFrom = Number.NaN;
    }
  }

  private beginSpinup(t: number, from: number, to: number): void {
    this.spinup = { startT: t, from, to, settleFrom: Number.NaN };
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
    this.counter += 1;
    this.group = {
      id: `${this.side}-drop-${Math.round(t)}-${this.counter}`,
      target,
      band,
      delta,
      tStart: t,
      balls: [{ tStart: t, tEnd: Number.NaN, vmin: current, vminT: t }],
      reboundPeak: current,
      reboundT: t,
      inBandRun: 0,
    };
  }

  /** Builds (or refreshes) the drop event of the open group and hands it over. */
  private emitDrop(): void {
    const group = this.group;
    if (group === null) {
      return;
    }
    const last = group.balls[group.balls.length - 1];
    const tEnd = Number.isFinite(last.tEnd) ? last.tEnd : this.lastSampleT;
    // samples of this segment only: the next target segment must not leak in
    const samples: Sample[] = [];
    for (const sample of this.samples) {
      if (sample.t < group.tStart - PRE_MS) {
        continue;
      }
      if (sample.target !== group.target) {
        break;
      }
      if (sample.t > tEnd + POST_MS) {
        break;
      }
      samples.push(sample);
    }
    const balls = group.balls.map((ball) => this.buildBall(ball, samples, group.target));
    let vmin = Number.POSITIVE_INFINITY;
    let dutyPeak = Number.NaN;
    for (const ball of balls) {
      vmin = Math.min(vmin, ball.vmin);
      if (Number.isFinite(ball.dutyPeak)) {
        dutyPeak = Number.isFinite(dutyPeak) ? Math.max(dutyPeak, ball.dutyPeak) : ball.dutyPeak;
      }
    }
    if (!Number.isFinite(vmin)) {
      vmin = Number.NaN;
    }
    let overshoot = Number.NaN;
    for (const sample of samples) {
      if (sample.t >= tEnd && sample.t <= tEnd + OVERSHOOT_WINDOW_MS && Number.isFinite(sample.current)) {
        const over = sample.current - group.target;
        overshoot = Number.isFinite(overshoot) ? Math.max(overshoot, over) : over;
      }
    }
    this.onEvent({
      id: group.id,
      side: this.side,
      kind: 'drop',
      tStart: group.tStart,
      tEnd,
      target: group.target,
      fromTarget: Number.NaN,
      band: group.band,
      delta: group.delta,
      vmin,
      depth: Number.isFinite(vmin) ? group.target - vmin : Number.NaN,
      recoveryMs: tEnd - group.tStart,
      settledMs: Number.NaN,
      dutyPeak,
      overshoot,
      balls,
      samples,
      complete: true,
    });
  }

  private buildBall(ball: BallState, samples: Sample[], target: number): FlywheelBall {
    const tEnd = Number.isFinite(ball.tEnd) ? ball.tEnd : this.lastSampleT;
    let dutyPeak = Number.NaN;
    for (const sample of samples) {
      if (sample.t < ball.tStart || sample.t > tEnd || !Number.isFinite(sample.duty)) {
        continue;
      }
      dutyPeak = Number.isFinite(dutyPeak) ? Math.max(dutyPeak, sample.duty) : sample.duty;
    }
    // "how long the duty stays at its peak": the longest run inside PEAK_BAND of
    // the peak. A single sample would otherwise always report 0 s, which says
    // nothing about how long the controller was saturated.
    let peakMs = Number.NaN;
    if (Number.isFinite(dutyPeak)) {
      const floor = dutyPeak - PEAK_BAND;
      let runFrom = Number.NaN;
      let best = Number.NaN;
      for (const sample of samples) {
        if (sample.t < ball.tStart || sample.t > tEnd || !Number.isFinite(sample.duty)) {
          continue;
        }
        if (sample.duty >= floor) {
          if (!Number.isFinite(runFrom)) {
            runFrom = sample.t;
          }
          const span = sample.t - runFrom;
          best = Number.isFinite(best) ? Math.max(best, span) : span;
        } else {
          runFrom = Number.NaN;
        }
      }
      // a single-sample plateau still lasted one telemetry interval
      peakMs = Number.isFinite(best) ? (best > 0 ? best : SAMPLE_PERIOD_MS) : Number.NaN;
    }
    return {
      tStart: ball.tStart,
      tEnd,
      vmin: ball.vmin,
      vminT: ball.vminT,
      depth: target - ball.vmin,
      recoveryMs: tEnd - ball.tStart,
      dutyPeak,
      dutyPeakMs: peakMs,
    };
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
      balls: [],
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
