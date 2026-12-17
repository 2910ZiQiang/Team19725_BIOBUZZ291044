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
 * 掉速补偿触发线（事件卡 / duty 卡上的红色纵向虚线）。颜色比掉速带的红更纯，
 * 是为了和每个球各自的 `BALL_COLORS` 区分开：线说的是「机器人在这里动作」，
 * 色带说的才是「这一球」。
 */
export const TRIGGER_COLOR = '#e5484d';
export const TRIGGER_ALPHA = 0.85;
/** 图例里的名字（与 hover 提示同一措辞）。 */
export const TRIGGER_LABEL = '补偿触发';

/**
 * 标定特化卡（`AimModelCalibrationSimple` 的最后一发摘要）三个数字的配色。
 * 三个都取调色板里已有的颜色，只求一眼能把「仰角 / 速度 / 距离」分开。
 */
export const CALIB_PITCH_COLOR = '#a78bfa';
export const CALIB_VTGT_COLOR = TARGET_COLOR;
export const CALIB_RANGE_COLOR = '#34d399';

/** Duty (motor power) and its decomposition, drawn in the drop duty zoom. */
export const DUTY_COLOR_LIGHT = '#334155';
export const DUTY_COLOR_DARK = '#e2e8f0';
export const DUTY_KS_COLOR = '#f472b6';
export const DUTY_FF_COLOR = '#34d399';
export const DUTY_P_COLOR = '#fbbf24';
export const DUTY_I_COLOR = '#a78bfa';

/**
 * One colour per ball of a multi-ball drop event. The first ball keeps the
 * plain event colour, the next ones get their own so the "which dip belongs to
 * which shot" question is answered by colour alone.
 */
export const BALL_COLORS = [
  '#f87171',
  '#fbbf24',
  '#a78bfa',
  '#34d399',
  '#38bdf8',
  '#fb7185',
] as const;
/**
 * Highlight band of one ball. The band colour is mixed towards a neutral slate
 * by `spanColor()` and then drawn at this opacity: solid enough to read as a
 * block, dull enough that the velocity curve and the labels stay the sharpest
 * thing on the card.
 */
export const BALL_SPAN_ALPHA = 0.28;

/**
 * "Peak duration" of a ball: how long its duty stays within this distance of
 * the ball's peak. It is a plateau width, not a single sample, so a saturated
 * controller reports a usable number instead of 0 s.
 */
export const PEAK_BAND = 0.02;

/** Fallback duration of a one-sample plateau (one telemetry interval). */
export const SAMPLE_PERIOD_MS = 20;

/**
 * Telemetry caption candidates per flywheel, most specific first. The same
 * value is published under different captions depending on which test opmode
 * is running:
 *   - Turret / Shooter path : "shooterBig speed target (tick/s)"
 *   - FlywheelTest / sim     : "Big target (tick/s)"
 *   - single motor bench     : flat "target" / "velocity" (see FLAT_KEYS)
 */
export const KEY_CANDIDATES: Record<
  FlywheelSide,
  {
    target: string[];
    current: string[];
    duty: string[];
    ks: string[];
    ff: string[];
    p: string[];
    i: string[];
  }
> = {
  big: {
    target: ['shooterBig speed target (tick/s)', 'Big target (tick/s)'],
    current: ['shooterBig speed current (tick/s)', 'Big current (tick/s)'],
    duty: ['shooterBig power', 'Big power'],
    ks: ['shooterBig duty kS', 'shooterBig kS term'],
    ff: ['shooterBig duty FF', 'shooterBig FF term'],
    p: ['shooterBig duty P', 'shooterBig P term'],
    i: ['shooterBig duty I', 'shooterBig I term'],
  },
  small: {
    target: ['shooterSmall speed target (tick/s)', 'Small target (tick/s)'],
    current: ['shooterSmall speed current (tick/s)', 'Small current (tick/s)'],
    duty: ['shooterSmall power', 'Small power'],
    ks: ['shooterSmall duty kS', 'shooterSmall kS term'],
    ff: ['shooterSmall duty FF', 'shooterSmall FF term'],
    p: ['shooterSmall duty P', 'shooterSmall P term'],
    i: ['shooterSmall duty I', 'shooterSmall I term'],
  },
};

/** Captions of the single motor bench OpModes (FlywheelRun). */
export const FLAT_KEYS = {
  target: 'target',
  current: 'velocity',
  duty: 'duty',
} as const;

/** Flat duty composition captions of the bench OpMode (FlywheelRun.publishFlat). */
export const FLAT_DUTY_KEYS = {
  ks: 'kS term',
  ff: 'ffTerm',
  p: 'pTerm',
  i: 'iTerm',
} as const;

/** Telemetry captions that tell which flywheel a bench OpMode drives. */
export const FLAT_SIDE_HINT_KEYS = ['flywheel side', 'paramsSet'];

/**
 * 掉速次数计数器（FTC_Format.md §9.5，只在 `Shooter.telemetryDetailed` 打开时才发）。
 * 每触发一次掉速补偿 +1，是机器人端的状态机真值；大飞轮目前固定 MODE1、
 * 不发这些键，所以 big 侧实际总是抓不到，代码按「通道缺失」静默退化。
 */
export const DROP_EVENTS_KEYS: Record<FlywheelSide, string[]> = {
  big: ['shooterBig drop events'],
  small: ['shooterSmall drop events'],
};

// ---------------------------------------------------------------------------
// Event detection thresholds -- mirrors tools/tuning/analyze_launch_events.py
// ---------------------------------------------------------------------------

/** targets below this are ignored (idle / standby) */
export const MIN_TARGET = 500;
/** relative acceptance band of a steady segment (target_band in the python tool) */
export const TARGET_BAND = 0.02;
/**
 * Floor of the acceptance band (tick/s). The flywheel quantizes its velocity,
 * so `2% * target` alone gets unrealistically narrow at low targets; 40 is the
 * value the calibrated criterion set (`_flywheel/final_detector.py`, R1) uses.
 */
export const DROP_BAND_FLOOR = 40;

/**
 * R2: a dip counts as a ball only when its deepest error exceeds this (tick/s).
 * Calibrated on A0806: below 80 the velocity only quantizes, it does not dip.
 */
export const DROP_MIN_DEPTH = 80;
/**
 * R7: a "dip" deeper than this is not a ball -- it is a cold start or a target
 * change (the wheel is being pulled to a new speed), so no card is made.
 */
export const DROP_MAX_DEPTH = 500;
/** two error peaks closer than this are the same dip, split by quantization (ms) */
export const DROP_PEAK_DEDUP_MS = 120;

/**
 * Dwell requirements are expressed in TIME, not in frames: the robot may skip
 * captions on some frames to save bandwidth, so "10 consecutive frames" would
 * silently become an unpredictable amount of time. 200 ms is what 10 frames of
 * 20 ms meant in the python tool.
 */
/** time inside the band required to call a segment settled (ms) */
export const SETTLE_MS = 200;
/** a hole longer than this between two samples makes a dwell run start over (ms) */
export const SAMPLE_GAP_MS = 400;

// ---------------------------------------------------------------------------
// R4/R4b: which dips belong to the same burst (chain)
// ---------------------------------------------------------------------------

/**
 * R4: two dips whose deepest points are further apart than this are candidates
 * for two separate bursts -- but only if the wheel got back to speed in
 * between (R4b). Calibrated on A0806, where the on-to-on distance inside a
 * burst is 0.16..0.39 s and between bursts 0.41 s or more: 0.4 s sits in the
 * empty gap between the two clusters.
 */
export const DROP_CHAIN_GAP_MS = 400;
/**
 * R4b: how long the detector waits after the last ball recovered before it
 * freezes the card. The burst can only be declared over once the wheel is back
 * at speed, which is exactly the 0.4 s window above.
 */
export const DROP_CHAIN_CLOSE_MS = 400;
/**
 * R4b guard: a wheel that never recovers (it stays below target for seconds
 * during a long burst) must not keep a card open forever, so the chain is
 * force-closed after this long.
 */
export const DROP_CHAIN_MAX_MS = 3000;
/** how far back the streaming re-scan of the velocity profile looks (ms) */
export const DROP_SCAN_LOOKBACK_MS = 6000;

/**
 * The wheel counts as "at speed" (and drop detection arms) when
 * `|target - v| <= this`. A fixed absolute value on purpose: at target 1600 the
 * closed loop settles 20..60 below target, so a 2% band would almost never be
 * reached and a burst would never end its recovery period.
 */
export const SEGMENT_ARM_ABS = 60;
/** consecutive packets at speed required before arming a target segment */
export const DROP_ARM_PACKETS = 2;
/**
 * R8: inside a burst, a dip shallower than this fraction of the next dip's
 * depth is a "shoulder" -- the wheel fell halfway, paused, then fell on. The
 * operator ruled such a step is not a ball. Calibrated on A0806: real balls sit
 * at 0.474 and above, the known shoulder at 0.38, so 0.5 sits in the empty gap.
 */
export const SHOULDER_RATIO = 0.5;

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
