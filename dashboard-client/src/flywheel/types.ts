/** Flywheel dashboard core types. */

export type FlywheelSide = 'big' | 'small';

/** One telemetry record of a flywheel (values may be NaN when a key is absent). */
export type Sample = {
  /** epoch milliseconds (packet timestamp) */
  t: number;
  /** target velocity in tick/s */
  target: number;
  /** current velocity in tick/s */
  current: number;
  /** motor power (0..1), NaN when not published */
  duty: number;
  /** duty composition: static friction feed-forward term (NaN when not published) */
  dutyKs: number;
  /** duty composition: velocity feed-forward term */
  dutyFf: number;
  /** duty composition: proportional term */
  dutyP: number;
  /** duty composition: integral term */
  dutyI: number;
};

/** Duty composition of one sample (feed-forward + PID), NaN when not published. */
export type DutyParts = {
  ks: number;
  ff: number;
  p: number;
  i: number;
};

export const EMPTY_DUTY_PARTS: DutyParts = {
  ks: Number.NaN,
  ff: Number.NaN,
  p: Number.NaN,
  i: Number.NaN,
};

/**
 * One ball fired while the flywheel was at speed: the velocity dip it caused
 * and the recovery that followed it. A drop event holds one ball per shot; when
 * the shots come faster than the wheel can recover they are grouped into the
 * same event and each ball keeps its own colour in the charts.
 */
export type FlywheelBall = {
  /** epoch ms where the velocity started to fall (or the rebound peak of the previous ball) */
  tStart: number;
  /** epoch ms where this ball's dip ended: back in band, or the rebound peak before the next ball */
  tEnd: number;
  /** lowest velocity of this ball (tick/s) */
  vmin: number;
  /** epoch ms of vmin */
  vminT: number;
  /** target - vmin of this ball (tick/s) */
  depth: number;
  /** tEnd - tStart (ms) */
  recoveryMs: number;
  /** peak duty observed inside this ball's span (NaN without duty data) */
  dutyPeak: number;
  /** how long the duty stayed at its peak (ms, NaN without duty data) */
  dutyPeakMs: number;
};

/**
 * spinup-start : target went from standstill (or a low value) up to a running
 *                speed -- the wheel is spinning up from rest.
 * spinup-step  : target was already at a running speed and was raised by a
 *                large step -- the wheel is asked for a higher speed.
 * drop         : the velocity dropped below the target while holding a constant
 *                target (launch / ball contact).
 */
export type FlywheelEventKind = 'spinup-start' | 'spinup-step' | 'drop';

export type FlywheelEvent = {
  id: string;
  side: FlywheelSide;
  kind: FlywheelEventKind;
  /** epoch ms of the event start (target step / first ball) */
  tStart: number;
  /** epoch ms of the event end (settled / last ball recovered) */
  tEnd: number;
  /** target velocity of the event (drop: segment target, spinup: new target) */
  target: number;
  /** spinup: target before the step (NaN for drop) */
  fromTarget: number;
  /** acceptance band of the event (tick/s) */
  band: number;
  /** drop threshold (tick/s, NaN for spinup) */
  delta: number;
  /** drop: lowest velocity of the whole event (NaN for spinup) */
  vmin: number;
  /** drop: target - vmin of the whole event, NOT displayed any more (NaN for spinup) */
  depth: number;
  /** drop: time from the event start to its end (ms, NaN for spinup) */
  recoveryMs: number;
  /** spinup: time from step to settled (ms, NaN if never settled) */
  settledMs: number;
  /** peak duty observed while the event was recorded (NaN without duty data) */
  dutyPeak: number;
  /** drop: max velocity overshoot after recovery (ms window below 2 s) */
  overshoot: number;
  /** drop: one entry per ball fired in this event (empty for spinup) */
  balls: FlywheelBall[];
  /** zoomed samples captured for the event chart */
  samples: Sample[];
  /** true once the post-event window has been collected and the chart frozen */
  complete: boolean;
};
