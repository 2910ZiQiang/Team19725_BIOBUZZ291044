import type { FlywheelSide } from './types';

export const SIDE_LABEL: Record<FlywheelSide, string> = {
  small: '小飞轮',
  big: '大飞轮',
};

export const SIDE_ORDER: FlywheelSide[] = ['small', 'big'];

/** Chart colors (shared by the live, full-time and event charts). */
export const TARGET_COLOR = '#fb923c';
export const CURRENT_COLOR = '#38bdf8';
export const BAND_COLOR = '#94a3b8';
export const VMIN_COLOR = '#f87171';
export const SPAN_COLOR = 'rgba(251, 146, 60, 0.12)';

/**
 * Telemetry caption candidates per flywheel, most specific first. The same
 * value is published under different captions depending on which test opmode
 * is running:
 *   - Turret / Shooter path : "shooterBig speed target (tick/s)"
 *   - FlywheelTest / sim     : "Big target (tick/s)"
 *   - single motor bench     : flat "target" / "velocity" (see FLAT_KEYS)
 */
export const KEY_CANDIDATES: Record<FlywheelSide, { target: string[]; current: string[]; duty: string[] }> = {
  big: {
    target: ['shooterBig speed target (tick/s)', 'Big target (tick/s)'],
    current: ['shooterBig speed current (tick/s)', 'Big current (tick/s)'],
    duty: ['shooterBig power', 'Big power'],
  },
  small: {
    target: ['shooterSmall speed target (tick/s)', 'Small target (tick/s)'],
    current: ['shooterSmall speed current (tick/s)', 'Small current (tick/s)'],
    duty: ['shooterSmall power', 'Small power'],
  },
};

/** Captions of the single motor bench OpModes (FlywheelRun). */
export const FLAT_KEYS = { target: 'target', current: 'velocity', duty: 'duty' } as const;

/** Telemetry captions that tell which flywheel a bench OpMode drives. */
export const FLAT_SIDE_HINT_KEYS = ['flywheel side', 'paramsSet'];

// ---------------------------------------------------------------------------
// Event detection thresholds -- mirrors tools/tuning/analyze_launch_events.py
// ---------------------------------------------------------------------------

/** targets below this are ignored (idle / standby) */
export const MIN_TARGET = 500;
/** relative acceptance band of a steady segment (target_band in the python tool) */
export const TARGET_BAND = 0.02;
/** velocity quantization step (tick/s) of the flywheel, keeps the band sane */
export const TARGET_QUANT_STEP = 20;

/** drop trigger: target - velocity > max(ABS, FRAC * target) */
export const DROP_DELTA_ABS = 100;
export const DROP_DELTA_FRAC = 0.06;

/**
 * Dwell requirements are expressed in TIME, not in frames: the robot may skip
 * captions on some frames to save bandwidth, so "10 consecutive frames" would
 * silently become an unpredictable amount of time. 200 ms is what 10 frames of
 * 20 ms meant in the python tool.
 */
/** time inside the band required to call a segment settled (ms) */
export const SETTLE_MS = 200;
/** time inside 2x band required before a drop may trigger (ms) */
export const ARM_MS = 200;
/** minimum time on a constant target before a drop may trigger (ms) */
export const ARM_MIN_MS = 250;
/** time inside the band required to call a drop recovered (ms) */
export const RECOVER_MS = 200;
/** a hole longer than this between two samples makes a dwell run start over (ms) */
export const SAMPLE_GAP_MS = 400;

/** target step that opens a spin-up event (tick/s) */
export const STEP_THRESHOLD = 500;
/** give up waiting for a spin-up to settle after this long (ms) */
export const SPINUP_TIMEOUT_MS = 8000;

/** zoom window around an event (ms) */
export const PRE_MS = 300;
export const POST_MS = 1000;
export const SPINUP_POST_MS = 300;

/** history kept in the detector ring buffer (ms) */
export const SAMPLES_RETENTION_MS = 12000;
/** full-time chart history kept in the engine (ms) -- 30 min */
export const HISTORY_RETENTION_MS = 30 * 60 * 1000;
/** overshoot is measured in this window after a drop recovered (ms) */
export const OVERSHOOT_WINDOW_MS = 2000;

/** events kept in memory / event charts shown at once */
export const MAX_EVENTS = 200;
export const MAX_EVENT_CARDS = 15;

// ---------------------------------------------------------------------------
// Session / retention -- the whole history survives an opmode stop and is only
// dropped when the next opmode run really starts (see useFlywheelIngest)
// ---------------------------------------------------------------------------

/** no telemetry for this long means the stream stopped (ms) */
export const STALL_MS = 1500;
/** a packet this much older than the newest one means the robot clock restarted (ms) */
export const CLOCK_BACKSTEP_MS = 1000;
/** live window of the two target/current graphs (ms) */
export const LIVE_WINDOW_MS = 1000;
