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
  /** epoch ms of the event start (target step / drop start) */
  tStart: number;
  /** epoch ms of the event end (settled / recovered) */
  tEnd: number;
  /** target velocity of the event (drop: segment target, spinup: new target) */
  target: number;
  /** spinup: target before the step (NaN for drop) */
  fromTarget: number;
  /** acceptance band of the event (tick/s) */
  band: number;
  /** drop threshold (tick/s, NaN for spinup) */
  delta: number;
  /** drop: minimum velocity reached (NaN for spinup) */
  vmin: number;
  /** drop: target - vmin (NaN for spinup) */
  depth: number;
  /** drop: time from drop start to recovery (ms, NaN for spinup) */
  recoveryMs: number;
  /** spinup: time from step to settled (ms, NaN if never settled) */
  settledMs: number;
  /** peak duty observed while the event was recorded (NaN without duty data) */
  dutyPeak: number;
  /** drop: max velocity overshoot after recovery (ms window below 2 s) */
  overshoot: number;
  /** zoomed samples captured for the event chart */
  samples: Sample[];
  /** true once the post-event window has been collected and the chart frozen */
  complete: boolean;
};
