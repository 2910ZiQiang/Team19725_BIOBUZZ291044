import {
  DROP_ARM_PACKETS,
  DROP_BAND_FLOOR,
  DROP_CHAIN_CLOSE_MS,
  DROP_CHAIN_GAP_MS,
  DROP_CHAIN_MAX_MS,
  DROP_MAX_DEPTH,
  DROP_MIN_DEPTH,
  DROP_PEAK_DEDUP_MS,
  DROP_SCAN_LOOKBACK_MS,
  MIN_TARGET,
  OVERSHOOT_WINDOW_MS,
  PEAK_BAND,
  POST_MS,
  PRE_MS,
  SAMPLES_RETENTION_MS,
  SAMPLE_GAP_MS,
  SAMPLE_PERIOD_MS,
  SEGMENT_ARM_ABS,
  SETTLE_MS,
  SPINUP_POST_MS,
  SPINUP_TIMEOUT_MS,
  STEP_THRESHOLD,
  SHOULDER_RATIO,
  TARGET_BAND,
} from './constants';
import type {
  DutyParts,
  FlywheelBall,
  FlywheelEvent,
  FlywheelSide,
  Sample,
} from './types';

type SpinupState = {
  startT: number;
  from: number;
  to: number;
  /** start of the current run inside the band (NaN = not inside) */
  settleFrom: number;
};

/** One dip of the velocity profile, as the streaming scan finds it. */
type Dip = {
  /** index of the deepest sample inside `samples` */
  peak: number;
  /** index of the rebound peak that closes the dip */
  end: number;
};

/** One ball of a drop card, kept by TIME so it survives the ring buffer pruning. */
type DropBall = {
  /** time of the deepest sample (the shot) */
  peakT: number;
  /** time of the rebound peak after the dip */
  endT: number;
};

/**
 * A drop card is one burst (chain): the dips whose deepest points are closer
 * than DROP_CHAIN_GAP_MS, or whose wheel never got back to speed in between.
 * One card, one chart, one colour per ball.
 */
type DropCard = {
  id: string;
  target: number;
  band: number;
  delta: number;
  balls: DropBall[];
  tStart: number;
  tEnd: number;
  /** set once the burst is over; the card then waits for its post window */
  closed: boolean;
  /** when the post window is complete and the card can be emitted (ms) */
  emitAt: number;
};

type PendingEvent = {
  event: FlywheelEvent;
  /** no more samples are collected once the clock passes this (ms) */
  closeAt: number;
  lastT: number;
};

/** |target - current| <= band is the "at speed" condition of a segment. */
function bandOf(target: number): number {
  return Math.max(TARGET_BAND * target, DROP_BAND_FLOOR);
}

/** R1/R2: a sample belongs to a dip when `target - v` is above the band floor. */
function errorOf(sample: Sample): number {
  return sample.target - sample.current;
}

/**
 * Index of the sample at `t`. A ball is remembered by its TIME so it survives
 * the ring buffer pruning that happens while the burst is still open; the
 * samples of the card are a monotonic list, so a binary search is exact.
 */
function findSampleAt(samples: Sample[], t: number): number {
  let lo = 0;
  let hi = samples.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (samples[mid].t < t) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  return lo;
}

/**
 * Client side implementation of the calibrated criterion set
 * (`_flywheel/final_detector.py`, rules R0..R8) for one flywheel, plus the
 * spin-up detector of the preset.
 *
 * The burst rules are evaluated on the WHOLE segment profile instead of on the
 * last packet, because every rule needs local extrema:
 *
 *   R1  a sample is "in a dip" while `target - v` exceeds the band
 *   R2  a dip starts at its DEEPEST point (the launch instant)
 *   R3  a dip ends at the first local maximum of the velocity after that point
 *       (the rebound peak); for the last ball of a burst the same point is the
 *       "back at speed" instant, so no branch is needed
 *   R4  dips whose deepest points are > 0.4 s apart start a new burst
 *   R4b ...unless the wheel never got back to speed in between (a burst that
 *       never recovered still counts as one burst)
 *   R7  a dip deeper than DROP_MAX_DEPTH is a cold start / target change
 *   R8  inside a burst a dip less than SHOULDER_RATIO of the next dip's depth
 *       is a "shoulder" (a half step of one fall), not a ball of its own
 *
 * The scan is re-run on a bounded window every packet, so a burst is recognised
 * as soon as its first dip exists and keeps growing while more balls land. The
 * card is emitted DROP_CHAIN_CLOSE_MS after the last ball recovered (plus the
 * post window), and from then on it is a frozen snapshot -- the charts stay
 * static, exactly as before.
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

  /** open drop card (the burst that is still growing) */
  private card: DropCard | null = null;

  /** epoch ms of the last packet, used by the forced close of a burst */
  private lastSampleT = Number.NaN;

  /**
   * Consecutive packets at speed, used to arm drop detection once per target
   * segment. While a burst runs the wheel sits below target for a while, so
   * re-arming between balls would swallow every shot after the first one.
   */
  private settleRun = 0;

  /** latched once the wheel has been at speed on this target */
  private armed = false;

  /**
   * Time of the last dip that was already reported. Dips at or before it are
   * ignored, so a burst that has just been emitted cannot be found again while
   * it is still inside the scan window.
   */
  private dropWatermark = Number.NaN;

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
    this.card = null;
    this.lastSampleT = Number.NaN;
    this.settleRun = 0;
    this.armed = false;
    this.dropWatermark = Number.NaN;
  }

  /**
   * Feeds one telemetry sample; samples with missing values are ignored.
   *
   * `dropEvents` 是机器人端的掉速计数器（`shooterSmall drop events`），只有
   * detailed 遥测打开时才存在；缺通道时传 NaN，检测逻辑本身完全不依赖它 ——
   * 它只是被原样收进 Sample，供事件卡/duty 卡定位「补偿触发」时刻。
   */
  push(
    t: number,
    target: number,
    current: number,
    duty: number,
    parts?: DutyParts,
    dropEvents: number = Number.NaN,
  ): void {
    if (
      !Number.isFinite(t) ||
      !Number.isFinite(target) ||
      !Number.isFinite(current)
    ) {
      return;
    }
    // A hole in the stream (dropped captions / lost packets) must not be
    // counted as time spent inside a band, otherwise a long gap would settle a
    // spin-up that never actually settled, and a burst would be bridged across
    // a stretch of data that does not exist.
    const hole =
      Number.isFinite(this.lastSampleT) && t - this.lastSampleT > SAMPLE_GAP_MS;
    if (hole) {
      this.settleRun = 0;
      if (this.spinup) {
        this.spinup.settleFrom = Number.NaN;
      }
    }
    this.lastSampleT = t;
    const sample: Sample = {
      t,
      target,
      current,
      duty: Number.isFinite(duty) ? duty : Number.NaN,
      dutyKs:
        parts !== undefined && Number.isFinite(parts.ks)
          ? parts.ks
          : Number.NaN,
      dutyFf:
        parts !== undefined && Number.isFinite(parts.ff)
          ? parts.ff
          : Number.NaN,
      dutyP:
        parts !== undefined && Number.isFinite(parts.p) ? parts.p : Number.NaN,
      dutyI:
        parts !== undefined && Number.isFinite(parts.i) ? parts.i : Number.NaN,
      dropEvents: Number.isFinite(dropEvents) ? dropEvents : Number.NaN,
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

    this.track(t, target, current, hole);
  }

  private onTargetChange(t: number, target: number): void {
    const previous = this.segTarget;

    // a new target always closes a drop card: its dips belong to the old segment
    if (this.card !== null) {
      this.freezeCard();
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
    this.settleRun = 0;
    this.armed = false;

    if (
      this.spinup === null &&
      target >= MIN_TARGET &&
      target - previous >= STEP_THRESHOLD
    ) {
      this.beginSpinup(t, previous, target);
    }
  }

  private track(
    t: number,
    target: number,
    current: number,
    hole: boolean,
  ): void {
    const band = bandOf(target);
    const error = errorOf({ t, target, current } as Sample);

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
      if (
        Number.isFinite(this.spinup.settleFrom) &&
        t - this.spinup.settleFrom >= SETTLE_MS
      ) {
        this.finishSpinup(t, true);
      } else if (t - this.spinup.startT >= SPINUP_TIMEOUT_MS) {
        this.finishSpinup(t, false);
      }
    }

    if (target < MIN_TARGET) {
      // target dropped to idle: whatever was open belongs to the old segment
      if (this.card !== null) {
        this.freezeCard();
      }
      this.settleRun = 0;
      this.armed = false;
      return;
    }

    // Arming: the wheel has to have been at speed before a shot can be seen.
    // That is what keeps a spin-up or a target step out of the cards.
    if (Math.abs(error) <= SEGMENT_ARM_ABS) {
      this.settleRun += 1;
      if (this.settleRun >= DROP_ARM_PACKETS && this.spinup === null) {
        this.armed = true;
      }
    } else {
      this.settleRun = 0;
    }

    if (!this.armed) {
      return;
    }

    // A hole in the stream makes the local extrema inside it unreliable (the
    // dip may have happened while nothing was captured), so the burst is closed
    // at the last real sample instead of being bridged over. It is NOT frozen
    // right here: the card still owns its post window, and the first sample
    // after the hole is often the deepest point of the NEXT ball. Freezing on
    // the hole would cut the window exactly there -- a "1 ball" card whose chart
    // ends on another ball's fall -- while the merge branch of scanBurst() can
    // still pull that dip into this card.
    if (hole && this.card !== null) {
      this.card.closed = true;
      this.card.emitAt = this.card.tEnd + POST_MS;
    }

    this.scanBurst(t, target, band);
  }

  /**
   * Re-derives the dip list of the open (or just started) burst from the
   * segment profile, then refreshes the card; once the burst is over the card
   * stops growing and is emitted after its post window has been collected.
   */
  private scanBurst(t: number, target: number, band: number): void {
    const samples = this.samples;
    const card = this.card;
    // NOTE: a card that is merely `closed` is NOT skipped here. The chain rules
    // can split a dip off a burst whose card is already in its post window;
    // that dip would then be drawn inside this card's own chart window, i.e. a
    // card captioned "1 ball" would show a second drop. The merge branch below
    // pulls such a dip back into this card and re-opens it.
    //
    // The post window is only really over while no fall is still in progress at
    // its end: a window cut in the middle of a dip would show the beginning of
    // the NEXT ball on a card that does not count it. Such a fall is waited for
    // (bounded by DROP_CHAIN_MAX_MS) and then merged below. `windowOver` is the
    // "this card is done" decision, taken after the dips are known.
    let windowOver = false;
    if (card !== null && card.closed) {
      const newest = samples[samples.length - 1];
      if (t >= card.emitAt) {
        if (
          newest !== undefined &&
          errorOf(newest) > band &&
          t - card.tStart < DROP_CHAIN_MAX_MS
        ) {
          card.emitAt = t + POST_MS;
        } else {
          windowOver = true;
        }
      }
    }
    if (samples.length < 3) {
      if (windowOver) {
        this.freezeCard();
      }
      return;
    }
    // The scan window is a fixed lookback, NOT anchored on the open card. Every
    // rule (dedup of a quantized bottom, R4/R4b burst splitting, R8 shoulder)
    // compares a dip with its neighbours, so the window has to reach back past
    // the ball that is being judged. Already reported dips are dropped by the
    // watermark below instead.
    const from = Math.max(this.segStartT, t - DROP_SCAN_LOOKBACK_MS);
    let i0 = 0;
    while (i0 < samples.length && samples[i0].t < from) {
      i0 += 1;
    }
    if (samples.length - i0 < 3) {
      if (windowOver) {
        this.freezeCard();
      }
      return;
    }

    const dips = this.findDips(samples, i0, band);
    // A frozen card stays in the ring buffer for a while, so its dips would be
    // found again on the next packet. Everything at or before the watermark has
    // already been reported.
    const fresh = dips.filter(
      (dip) =>
        !Number.isFinite(this.dropWatermark) ||
        samples[dip.peak].t > this.dropWatermark,
    );
    if (fresh.length === 0) {
      if (windowOver) {
        // nothing new inside the post window and no fall in progress: done
        this.freezeCard();
      }
      return;
    }
    // findDips() returns the tail of the dip list -- the burst that is still
    // open. If that tail now starts later than the card's own first ball, the
    // chain rules split the burst. That does NOT by itself mean the card is
    // over: the chart window of this card runs to `tEnd + POST_MS`, so a dip
    // that lands inside it would be drawn as a second drop on a card captioned
    // "1 ball". The window, not the chain rule, decides where the card is cut.
    let append = false;
    if (card !== null && samples[fresh[0].peak].t > card.balls[0].peakT) {
      // R8 looks at the NEXT dip, which may have landed in the new burst: a card
      // that holds nothing but a shoulder is retracted here instead of being
      // emitted as a ball of its own.
      const last = card.balls[card.balls.length - 1];
      const lastIdx = findSampleAt(samples, last.peakT);
      const gap = samples[fresh[0].peak].t - last.peakT;
      if (
        card.balls.length === 1 &&
        lastIdx >= 0 &&
        gap <= DROP_CHAIN_GAP_MS &&
        errorOf(samples[lastIdx]) <
          SHOULDER_RATIO * errorOf(samples[fresh[0].peak])
      ) {
        card.balls.length = 0;
      }
      const peakT = samples[fresh[0].peak].t;
      // The window end is `emitAt`, which may have been pushed past `tEnd +
      // POST_MS` while a fall was still in progress at its edge. A dip inside
      // the window the card will actually draw belongs to this card.
      append =
        card.balls.length > 0 &&
        peakT <= Math.max(card.emitAt, card.tEnd + POST_MS) &&
        peakT - card.balls[0].peakT <= DROP_CHAIN_MAX_MS;
      if (!append) {
        this.freezeCard();
      }
    }
    if (this.card === null) {
      const lead = Math.max(i0, fresh[0].peak - 1);
      this.beginCard(target, band, samples[lead].t);
    }
    const open = this.card;
    if (open === null) {
      return;
    }

    // Dips already on the card stay: `fresh` is rebuilt from a lookback window
    // on every packet and, after a chain split, only holds the newer part of
    // the burst.
    const known = append
      ? open.balls[open.balls.length - 1].peakT
      : Number.NEGATIVE_INFINITY;
    const added = fresh
      .map((dip) => ({
        peakT: samples[dip.peak].t,
        endT: samples[dip.end].t,
      }))
      .filter((ball) => ball.peakT > known);
    if (append) {
      // the new ball moved the end of the burst, so the post window and the
      // "is it over" decision below have to be taken again from scratch
      open.closed = false;
      open.emitAt = Number.POSITIVE_INFINITY;
      open.balls = open.balls.concat(added);
    } else {
      open.balls = added;
    }
    open.tStart = open.balls[0].peakT;
    open.tEnd = open.balls[open.balls.length - 1].endT;

    // The post window was already collected and nothing landed in it: emit now.
    // (When a dip WAS merged above, `append` re-opened the card and the window
    // is taken again from the new end below.)
    if (windowOver && !append) {
      this.freezeCard();
      return;
    }

    // The burst is over once the last ball has recovered: either the wheel has
    // been back at speed for DROP_CHAIN_CLOSE_MS (so nothing else is coming),
    // or the chain has been open for too long (a wheel that never recovers).
    if (
      t - open.tEnd >= DROP_CHAIN_CLOSE_MS ||
      t - open.tStart >= DROP_CHAIN_MAX_MS
    ) {
      open.closed = true;
      open.emitAt = open.tEnd + POST_MS;
      if (t >= open.emitAt) {
        this.freezeCard();
      }
    }
  }

  /**
   * R1..R4b, R7, R8 on the profile `samples[i0..]`.
   *
   * A dip is a maximal run of samples whose error is above the band. Its start
   * is the run's deepest sample (R2) and its end is the first sample after it
   * where the error stops decreasing (R3). Runs closer than
   * DROP_PEAK_DEDUP_MS are the same dip split by velocity quantization.
   */
  private findDips(samples: Sample[], i0: number, band: number): Dip[] {
    const n = samples.length;
    // R1: the window that can hold a dip runs from the first to the last sample
    // whose error is above the band.
    let lo = -1;
    let hi = -1;
    for (let k = i0; k < n; k += 1) {
      if (errorOf(samples[k]) > band) {
        if (lo < 0) {
          lo = k;
        }
        hi = k;
      }
    }
    if (lo < 0) {
      return [];
    }

    // R2: every dip starts at a local maximum of the error, i.e. at a local
    // minimum of the velocity -- the deepest point of the fall. The sample
    // before `lo` is out of band by construction, so a dip that begins at the
    // very first in-band sample is still a maximum; the last in-band sample is
    // accepted too, otherwise a wheel that recovers within one packet would
    // never report its final dip.
    const peaks: number[] = [];
    let i = lo;
    while (i <= hi) {
      let j = i;
      while (j + 1 <= hi && errorOf(samples[j + 1]) === errorOf(samples[i])) {
        j += 1;
      }
      const left = i > 0 && errorOf(samples[i]) > errorOf(samples[i - 1]);
      const right = j >= hi || errorOf(samples[j]) > errorOf(samples[j + 1]);
      if (left && right) {
        peaks.push((i + j) >> 1);
      }
      i = j + 1;
    }

    // The profile is still in band at the newest sample, so the fall has not
    // bottomed out yet: a maximum that nothing has fallen below is provisional
    // and must not be reported as a ball. It is reported one packet later, once
    // the error drops after it (offline this is simply "the deepest sample").
    const rising = hi === n - 1;
    const settled = rising
      ? peaks.filter((peak) => {
          for (let k = peak + 1; k <= hi; k += 1) {
            if (errorOf(samples[k]) < errorOf(samples[peak])) {
              return true;
            }
          }
          return false;
        })
      : peaks;

    // R7 + minimum depth: a dip too shallow only quantizes, one deeper than
    // DROP_MAX_DEPTH is a cold start or a target change, not a ball. A dip that
    // sits right after a target change is the wheel being pulled towards the new
    // target, not a shot -- its error is large simply because the target moved.
    const isTargetChange = (peak: number): boolean => {
      const target = samples[peak].target;
      const from = Math.max(0, peak - 7);
      for (let k = from; k <= peak; k += 1) {
        if (samples[k].target !== target || samples[k].current < 1) {
          return true;
        }
      }
      return false;
    };
    const ded: number[] = [];
    for (const peak of settled) {
      const depth = errorOf(samples[peak]);
      if (depth < DROP_MIN_DEPTH || depth > DROP_MAX_DEPTH) {
        continue;
      }
      if (isTargetChange(peak)) {
        continue;
      }
      if (ded.length > 0) {
        const last = ded[ded.length - 1];
        if (samples[peak].t - samples[last].t <= DROP_PEAK_DEDUP_MS) {
          // same dip, split in two by velocity quantization: keep the deeper half
          if (depth > errorOf(samples[last])) {
            ded[ded.length - 1] = peak;
          }
          continue;
        }
      }
      ded.push(peak);
    }
    if (ded.length === 0) {
      return [];
    }

    // R8: a "shoulder" (a half step of one fall, the wheel paused halfway and
    // fell on) is not a ball of its own. Measured against the next dip of the
    // same raw burst, before the recovery rule is applied.
    const keep: number[] = [];
    for (let k = 0; k < ded.length; k += 1) {
      const next = ded[k + 1];
      const sameRawBurst =
        next !== undefined &&
        samples[next].t - samples[ded[k]].t <= DROP_CHAIN_GAP_MS;
      if (
        sameRawBurst &&
        errorOf(samples[ded[k]]) < SHOULDER_RATIO * errorOf(samples[next])
      ) {
        continue;
      }
      keep.push(ded[k]);
    }
    const balls = keep.length > 0 ? keep : ded;

    // R4/R4b: dips belong to the same burst while they are close, or while the
    // wheel never got back to speed in between. The scan window is bounded, so
    // the burst that is still open is the tail of this list.
    let start = 0;
    for (let k = 1; k < balls.length; k += 1) {
      const far =
        samples[balls[k]].t - samples[balls[k - 1]].t > DROP_CHAIN_GAP_MS;
      const end = this.reboundAfter(samples, balls[k - 1], balls[k]);
      const recovered = this.recoveredBetween(samples, end, balls[k], band);
      if (far && recovered) {
        start = k;
      }
    }

    const dips: Dip[] = [];
    for (let k = start; k < balls.length; k += 1) {
      const stop = k + 1 < balls.length ? balls[k + 1] : n - 1;
      dips.push({
        peak: balls[k],
        end: this.reboundAfter(samples, balls[k], stop),
      });
    }
    return dips;
  }

  /** R3: first sample after `peak` where the error stops falling = rebound peak. */
  private reboundAfter(samples: Sample[], peak: number, stop: number): number {
    const n = Math.min(stop, samples.length - 1);
    let k = peak + 1;
    while (k < n) {
      const here = errorOf(samples[k]);
      if (here <= errorOf(samples[k - 1]) && here <= errorOf(samples[k + 1])) {
        return k;
      }
      k += 1;
    }
    return Math.max(peak, n);
  }

  /** R4b: true when the wheel was back at speed between two dips. */
  private recoveredBetween(
    samples: Sample[],
    from: number,
    to: number,
    band: number,
  ): boolean {
    for (let k = from; k <= to && k < samples.length; k += 1) {
      if (errorOf(samples[k]) <= band) {
        return true;
      }
    }
    return false;
  }

  /**
   * Keeps one sample out of the open card: nothing. The chart window of a card
   * is cut out of the detector ring buffer when the card is emitted, so a card
   * needs no memory of its own -- only its ball list by time.
   */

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

  private beginCard(target: number, band: number, fromT: number): void {
    this.counter += 1;
    this.card = {
      id: `${this.side}-drop-${Math.round(fromT)}-${this.counter}`,
      target,
      band,
      delta: DROP_MIN_DEPTH,
      balls: [],
      tStart: fromT,
      tEnd: fromT,
      closed: false,
      emitAt: Number.POSITIVE_INFINITY,
    };
  }

  /** Builds the drop event of the open card, hands it over and closes the card. */
  private freezeCard(): void {
    const card = this.card;
    this.card = null;
    if (card === null || card.balls.length === 0) {
      return;
    }
    // the zoom window of the chart: a little lead-in before the first ball, the
    // whole burst and POST_MS of tail -- all of it is still in the ring buffer
    const from = card.tStart - PRE_MS;
    const until = card.emitAt;
    const samples: Sample[] = [];
    for (const sample of this.samples) {
      if (
        sample.target !== card.target ||
        sample.t < from ||
        sample.t > until
      ) {
        continue;
      }
      samples.push(sample);
    }
    if (samples.length < 2) {
      return;
    }
    // A fall that never resolved inside the window is the beginning of another
    // ball: either it is still in progress, or the stream broke (hole) right
    // after it so no dip could ever be completed. Either way its frames must not
    // be part of THIS card -- a card captioned "1 ball" would otherwise show a
    // second drop. Everything after the last reported ball that is still out of
    // band is therefore cut off the tail of the window.
    const lastBallEnd = card.balls[card.balls.length - 1].endT;
    let tail = samples.length;
    while (
      tail > 2 &&
      samples[tail - 1].t > lastBallEnd &&
      errorOf(samples[tail - 1]) > card.band
    ) {
      tail -= 1;
    }
    samples.length = tail;
    // everything up to the last reported ball is history: it must not be
    // recognised a second time when the ring buffer still holds it
    this.dropWatermark = card.balls[card.balls.length - 1].peakT;

    const balls = card.balls.map((ball, index) =>
      this.buildBall(ball, index, card, samples),
    );
    let vmin = Number.POSITIVE_INFINITY;
    let dutyPeak = Number.NaN;
    for (const ball of balls) {
      vmin = Math.min(vmin, ball.vmin);
      if (Number.isFinite(ball.dutyPeak)) {
        dutyPeak = Number.isFinite(dutyPeak)
          ? Math.max(dutyPeak, ball.dutyPeak)
          : ball.dutyPeak;
      }
    }
    if (!Number.isFinite(vmin)) {
      vmin = Number.NaN;
    }
    const tEnd = balls[balls.length - 1].tEnd;
    let overshoot = Number.NaN;
    for (const sample of samples) {
      if (
        sample.t >= tEnd &&
        sample.t <= tEnd + OVERSHOOT_WINDOW_MS &&
        Number.isFinite(sample.current)
      ) {
        const over = sample.current - card.target;
        overshoot = Number.isFinite(overshoot)
          ? Math.max(overshoot, over)
          : over;
      }
    }
    const tStart = balls[0].tStart;
    this.onEvent({
      id: card.id,
      side: this.side,
      kind: 'drop',
      tStart,
      tEnd,
      target: card.target,
      fromTarget: Number.NaN,
      band: card.band,
      delta: card.delta,
      vmin,
      depth: Number.isFinite(vmin) ? card.target - vmin : Number.NaN,
      recoveryMs: tEnd - tStart,
      settledMs: Number.NaN,
      dutyPeak,
      overshoot,
      ballCount: balls.length,
      balls,
      samples,
      complete: true,
    });
  }

  private buildBall(
    ball: DropBall,
    index: number,
    card: DropCard,
    samples: Sample[],
  ): FlywheelBall {
    const peakIdx = findSampleAt(samples, ball.peakT);
    const endIdx = findSampleAt(samples, ball.endT);
    const sample = samples[peakIdx];
    const end = samples[endIdx];
    const tStart = sample.t;
    const tEnd = end.t;
    let dutyPeak = Number.NaN;
    for (const item of samples) {
      if (item.t < tStart || item.t > tEnd || !Number.isFinite(item.duty)) {
        continue;
      }
      dutyPeak = Number.isFinite(dutyPeak)
        ? Math.max(dutyPeak, item.duty)
        : item.duty;
    }
    // "how long the duty stays at its peak": the longest run inside PEAK_BAND of
    // the peak. A single sample would otherwise always report 0 s, which says
    // nothing about how long the controller was saturated.
    let peakMs = Number.NaN;
    if (Number.isFinite(dutyPeak)) {
      const floor = dutyPeak - PEAK_BAND;
      let runFrom = Number.NaN;
      let best = Number.NaN;
      for (const item of samples) {
        if (item.t < tStart || item.t > tEnd || !Number.isFinite(item.duty)) {
          continue;
        }
        if (item.duty >= floor) {
          if (!Number.isFinite(runFrom)) {
            runFrom = item.t;
          }
          const span = item.t - runFrom;
          best = Number.isFinite(best) ? Math.max(best, span) : span;
        } else {
          runFrom = Number.NaN;
        }
      }
      // a single-sample plateau still lasted one telemetry interval
      peakMs = Number.isFinite(best)
        ? best > 0
          ? best
          : SAMPLE_PERIOD_MS
        : Number.NaN;
    }

    // R5: the operator's drop definition -- "previous ball's end velocity minus
    // this ball's start velocity"; the first ball of a chain reports its depth.
    let drop = card.target - sample.current;
    let dropIsOwnDepth = true;
    let recoveredBefore = false;
    if (index > 0) {
      const prevIdx = findSampleAt(samples, card.balls[index - 1].endT);
      const prev = samples[prevIdx];
      drop = prev.current - sample.current;
      dropIsOwnDepth = false;
      recoveredBefore = this.recoveredBetween(
        samples,
        prevIdx,
        peakIdx,
        card.band,
      );
    } else {
      recoveredBefore = this.recoveredBetween(samples, 0, peakIdx, card.band);
    }

    return {
      tStart,
      tEnd,
      vmin: sample.current,
      vminT: tStart,
      depth: card.target - sample.current,
      recoveryMs: tEnd - tStart,
      drop,
      dropIsOwnDepth,
      recoveredBefore,
      dutyPeak,
      dutyPeakMs: peakMs,
    };
  }

  private createEvent(
    partial: Partial<FlywheelEvent> &
      Pick<FlywheelEvent, 'kind' | 'tStart' | 'tEnd' | 'target' | 'band'>,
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
      fromTarget: Number.isNaN(partial.fromTarget)
        ? Number.NaN
        : (partial.fromTarget as number),
      band: partial.band,
      delta: Number.isNaN(partial.delta)
        ? Number.NaN
        : (partial.delta as number),
      vmin: Number.isNaN(partial.vmin) ? Number.NaN : (partial.vmin as number),
      depth: Number.isNaN(partial.depth)
        ? Number.NaN
        : (partial.depth as number),
      recoveryMs: Number.isNaN(partial.recoveryMs)
        ? Number.NaN
        : (partial.recoveryMs as number),
      settledMs: Number.isNaN(partial.settledMs)
        ? Number.NaN
        : (partial.settledMs as number),
      dutyPeak: Number.NaN,
      overshoot: Number.NaN,
      ballCount: 0,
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
        dutyPeak = Number.isFinite(dutyPeak)
          ? Math.max(dutyPeak, sample.duty)
          : sample.duty;
      }
      if (
        event.kind === 'drop' &&
        sample.t >= event.tEnd &&
        sample.t <= event.tEnd + OVERSHOOT_WINDOW_MS
      ) {
        const over = sample.current - event.target;
        overshoot = Number.isFinite(overshoot)
          ? Math.max(overshoot, over)
          : over;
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
