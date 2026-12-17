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
  /**
   * Robot-side drop counter (`shooterSmall drop events`, sent only while
   * `Shooter.telemetryDetailed` is on). It is incremented by the flywheel
   * controller on the very frame it decides to compensate a drop, which makes
   * the increment frame the ground truth of the compensation trigger.
   * NaN when the robot does not publish the caption at all.
   */
  dropEvents: number;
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
 *
 * Both ends follow the calibrated criterion set: `tStart` is the DEEPEST point
 * of the dip (the launch instant, not the first packet below a line) and `tEnd`
 * is the rebound peak that follows it.
 */
export type FlywheelBall = {
  /** epoch ms of the deepest point of this dip (the shot itself) */
  tStart: number;
  /** epoch ms of the rebound peak after the dip */
  tEnd: number;
  /** lowest velocity of this ball (tick/s) */
  vmin: number;
  /** epoch ms of vmin; equal to tStart by construction */
  vminT: number;
  /** target - vmin of this ball (tick/s) */
  depth: number;
  /** tEnd - tStart (ms) */
  recoveryMs: number;
  /**
   * Drop of this ball against the previous one, as the operator defines it:
   * the velocity at the previous ball's rebound peak minus the velocity at this
   * ball's deepest point. A chain's first ball reports its own depth.
   */
  drop: number;
  /** true when `drop` is the ball's own depth (first ball of a chain) */
  dropIsOwnDepth: boolean;
  /** true when the wheel was back at speed between the previous ball and this one */
  recoveredBefore: boolean;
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
  /** epoch ms of the event start (target step / first ball's deepest point) */
  tStart: number;
  /** epoch ms of the event end (settled / last ball's rebound peak) */
  tEnd: number;
  /** target velocity of the event (drop: segment target, spinup: new target) */
  target: number;
  /** spinup: target before the step (NaN for drop) */
  fromTarget: number;
  /** acceptance band of the event (tick/s) */
  band: number;
  /** drop: minimum dip depth a ball needs (tick/s, NaN for spinup) */
  delta: number;
  /** drop: lowest velocity of the whole event (NaN for spinup) */
  vmin: number;
  /** drop: target - vmin of the whole event, NOT displayed any more (NaN for spinup) */
  depth: number;
  /** drop: time from the first ball's deepest point to the last rebound peak (ms) */
  recoveryMs: number;
  /** spinup: time from step to settled (ms, NaN if never settled) */
  settledMs: number;
  /** peak duty observed while the event was recorded (NaN without duty data) */
  dutyPeak: number;
  /** drop: max velocity overshoot after recovery (ms window below 2 s) */
  overshoot: number;
  /** drop: how many balls this card holds (same as balls.length when not empty) */
  ballCount: number;
  /** drop: one entry per ball fired in this event (empty for spinup) */
  balls: FlywheelBall[];
  /** zoomed samples captured for the event chart */
  samples: Sample[];
  /** true once the post-event window has been collected and the chart frozen */
  complete: boolean;
};
