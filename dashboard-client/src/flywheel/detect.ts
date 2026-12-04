import {
  ARM_BAND_ABS,
  ARM_MIN_MS,
  ARM_MS,
  BALL_MAX_MS,
  BALL_MIN_PACKETS,
  DROP_DELTA_ABS,
  DROP_DELTA_FRAC,
  DROP_GROUP_GAP_MS,
  MIN_TARGET,
  OVERSHOOT_WINDOW_MS,
  PEAK_BAND,
  PEAK_WINDOW_MS,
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
  /** packets that actually met the dip condition (a 1-packet spike is no shot) */
  below: number;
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
  /** consecutive received packets back ABOVE `target - delta` (RECOVER_PACKETS ends a ball) */
  aboveRun: number;
  /**
   * Samples collected while the group is open. The card is re-emitted every
   * time a ball closes, which can happen long after the dip, so the chart data
   * must live with the group instead of being read back from the ring buffer
   * (that one only keeps SAMPLES_RETENTION_MS).
   */
  samples: Sample[];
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

/** Median of the buffered readings; one packet is enough, three kill the spikes. */
function medianOf(values: number[]): number {
  if (values.length === 0) {
    return Number.NaN;
  }
  const sorted = values.slice().sort((a, b) => a - b);
  return sorted[Math.floor(sorted.length / 2)];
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

  /** the last few raw readings, used for the causal 3-packet median */
  private rawRing: number[] = [];

  /**
   * Highest smoothed reading of the last PEAK_WINDOW_MS. A ball starts DELTA
   * below this point, so a slow drift of the closed loop is not mistaken for a
   * shot while a real shot (which drops the wheel within a couple of packets)
   * still is.
   */
  private peakRing: { t: number; v: number }[] = [];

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
    this.rawRing = [];
    this.peakRing = [];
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
      this.rawRing = [];
      if (this.spinup) {
        this.spinup.settleFrom = Number.NaN;
      }
      if (this.group) {
        this.group.aboveRun = 0;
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
    this.collectForGroup(sample);

    // Single packets can read far off (the same instant may report 1600 and
    // 1380), so every decision below uses a causal 3-packet median. The trough
    // itself is still recorded from the raw value -- the median would hide it.
    this.rawRing.push(current);
    if (this.rawRing.length > 3) {
      this.rawRing.shift();
    }
    const smoothed = medianOf(this.rawRing);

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

    this.track(t, target, smoothed, current);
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
    this.peakRing = [];
    this.rawRing = [];

    if (this.spinup === null && target >= MIN_TARGET && target - previous >= STEP_THRESHOLD) {
      this.beginSpinup(t, previous, target);
    }
  }

  private track(t: number, target: number, current: number, raw: number): void {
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
      this.trackDrop(t, current, raw);
      return;
    }

    if (target < MIN_TARGET) {
      this.armed = false;
      this.inBandFrom = Number.NaN;
      this.peakRing = [];
      return;
    }

    if (Math.abs(error) <= ARM_BAND_ABS) {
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
    const peak = this.trackPeak(t, current);
    if (peak !== null && peak.v - current >= delta) {
      this.beginDrop(t, target, peak.t, current, band, delta);
    }
  }

  /** Keeps the samples of the open group for its (possibly much later) chart. */
  private collectForGroup(sample: Sample): void {
    const group = this.group;
    if (group === null) {
      return;
    }
    if (sample.target !== group.target) {
      return;
    }
    // the last ball can have been dropped as a one-packet spike, leaving the
    // group open with no ball at all
    const last = group.balls[group.balls.length - 1];
    const tEnd = last !== undefined && Number.isFinite(last.tEnd) ? last.tEnd : sample.t;
    if (sample.t > tEnd + POST_MS) {
      return;
    }
    group.samples.push(sample);
  }

  /** Keeps the highest smoothed reading of the last PEAK_WINDOW_MS. */
  private trackPeak(t: number, current: number): { t: number; v: number } | null {
    this.peakRing.push({ t, v: current });
    while (this.peakRing.length > 0 && this.peakRing[0].t < t - PEAK_WINDOW_MS) {
      this.peakRing.shift();
    }
    if (this.peakRing.length > 200) {
      this.peakRing.shift();
    }
    let best: { t: number; v: number } | null = null;
    for (const item of this.peakRing) {
      if (best === null || item.v > best.v) {
        best = item;
      }
    }
    return best;
  }

  private trackDrop(t: number, current: number, raw: number): void {
    const group = this.group;
    if (group === null) {
      return;
    }
    const last = group.balls[group.balls.length - 1];
    const error = group.target - current;

    if (!Number.isFinite(last.tEnd)) {
      // this ball is still falling / recovering. The trough comes from the raw
      // reading: the 3-packet median used for decisions would hide it.
      if (raw < last.vmin) {
        last.vmin = raw;
        last.vminT = t;
      }
      const below = error >= group.delta;
      if (below) {
        last.below += 1;
      }
      // A ball IS the excursion below `target - delta`: it ends when the speed is
      // back above that line for RECOVER_PACKETS consecutive packets, exactly the
      // rule the ground truth (analyze_launch_events.py) uses. Ending it on the
      // band or on a small rebound split one physical dip into two, and the
      // second half then never reached `delta` again from its own local peak.
      if (below) {
        group.aboveRun = 0;
      } else {
        group.aboveRun += 1;
      }
      const recovered = group.aboveRun >= RECOVER_PACKETS;
      const timedOut = t - last.tStart > BALL_MAX_MS;
      if (recovered || timedOut) {
        last.tEnd = t;
        group.aboveRun = 0;
        // the rebound peak is the next ball's reference point
        this.peakRing = [{ t, v: current }];
        if (last.below < BALL_MIN_PACKETS) {
          // a one-packet spike is noise, not a shot
          group.balls.pop();
          this.peakRing = [];
          if (group.balls.length === 0) {
            // nothing left to chart: forget the group entirely
            this.group = null;
          }
          return;
        }
        // publish at once: the operator wants to see the dip immediately, and the
        // card is replaced if another ball joins the group
        this.emitDrop();
      }
      return;
    }

    // the ball recovered: watch the rebound for the next shot. The group is
    // kept open on purpose -- a dip that starts within DROP_GROUP_GAP_MS of the
    // previous ball's recovery still belongs to the same card, and only a dip
    // that starts later proves the group is over.
    const peak = this.trackPeak(t, current);
    if (peak !== null && peak.v - current >= group.delta) {
      if (peak.t - last.tEnd > DROP_GROUP_GAP_MS) {
        this.emitDrop();
        this.group = null;
        this.armed = false;
        this.inBandFrom = Number.NaN;
        this.beginDrop(t, group.target, peak.t, current, group.band, group.delta);
        return;
      }
      group.balls.push({ tStart: peak.t, tEnd: Number.NaN, vmin: current, vminT: t, below: 1 });
      group.aboveRun = 0;
      this.peakRing = [];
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

  private beginDrop(t: number, target: number, tStart: number, current: number, band: number, delta: number): void {
    this.counter += 1;
    // the chart keeps a little lead-in before the dip, taken from the ring
    const pre: Sample[] = [];
    for (const sample of this.samples) {
      if (sample.t < tStart - PRE_MS) {
        continue;
      }
      if (sample.target !== target) {
        continue;
      }
      pre.push(sample);
    }
    this.group = {
      id: `${this.side}-drop-${Math.round(tStart)}-${this.counter}`,
      target,
      band,
      delta,
      tStart,
      balls: [{ tStart, tEnd: Number.NaN, vmin: current, vminT: t, below: 1 }],
      aboveRun: 0,
      samples: pre,
    };
    this.peakRing = [];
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
    const samples = group.samples;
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


