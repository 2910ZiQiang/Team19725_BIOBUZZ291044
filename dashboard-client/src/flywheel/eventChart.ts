import { drawChart } from './chart';
import type { ChartReferenceLine, ChartStyle } from './chart';
import {
  BALL_COLORS,
  BALL_SPAN_ALPHA,
  BAND_COLOR,
  CURRENT_COLOR,
  TARGET_COLOR,
} from './constants';
import type { FlywheelEvent } from './types';

/** Circled digits used to tell the balls of one drop group apart. */
export const BALL_MARKS = ['①', '②', '③', '④', '⑤', '⑥', '⑦', '⑧', '⑨', '⑩'];

export function ballMark(index: number): string {
  return BALL_MARKS[index] ?? `#${index + 1}`;
}

export function ballColor(index: number): string {
  return BALL_COLORS[index % BALL_COLORS.length];
}

/** `#rrggbb` + alpha -> `rgba(...)`, used for the per-ball highlight bands. */
export function withAlpha(hex: string, alpha: number): string {
  return `rgba(${hexToRgb(hex).join(', ')}, ${alpha})`;
}

function hexToRgb(hex: string): [number, number, number] {
  const value = hex.replace('#', '');
  const full =
    value.length === 3
      ? value
          .split('')
          .map((c) => c + c)
          .join('')
      : value;
  return [
    parseInt(full.slice(0, 2), 16),
    parseInt(full.slice(2, 4), 16),
    parseInt(full.slice(4, 6), 16),
  ];
}

/**
 * The highlight bands sit *behind* the curves, so a saturated block of colour
 * only fights with the trace and the labels on top of it. Mixing the ball colour
 * with a neutral slate keeps the hue that tells the balls apart while dropping
 * the chroma enough that the curve stays the brightest thing in the card.
 */
export function spanColor(hex: string, alpha = BALL_SPAN_ALPHA): string {
  const [r, g, b] = hexToRgb(hex);
  const neutral = 0.45;
  const mix = (channel: number, base: number) =>
    Math.round(channel * (1 - neutral) + base * neutral);
  return `rgba(${mix(r, 100)}, ${mix(g, 116)}, ${mix(b, 139)}, ${alpha})`;
}

function signedTicks(startT: number) {
  return (value: number) => `${((value - startT) / 1000).toFixed(2)}s`;
}

function velocity(value: number): string {
  return Number.isFinite(value) ? value.toFixed(0) : '—';
}

function seconds(value: number): string {
  return Number.isFinite(value) ? `${(value / 1000).toFixed(3)} s` : '未回速';
}

/**
 * Verdict of a drop card, worded the way a shot is called: one dip is a single
 * shot, several dips in the same burst are a burst ("连发"). It says nothing
 * about the trigger -- a shot is a dip, whether or not the trigger helped it.
 */
export function dropVerdict(count: number): string {
  if (count <= 1) {
    return '单发';
  }
  return count === 2 ? '连发 x2' : `超级连发 x${count}`;
}

/**
 * Footer lines of one event card. A drop card reports the ball count, the
 * lowest velocity and the dip depth of every ball (never a combined depth) and
 * the target velocity next to the recovery time.
 */
export function describeEvent(event: FlywheelEvent): string[] {
  if (event.kind === 'drop') {
    const balls = event.balls;
    const count = balls.length > 0 ? balls.length : 1;
    const lines: string[] = [`掉速 ${count} 球 · ${dropVerdict(count)}`];
    if (balls.length > 0) {
      // 跌幅 = 上一球回速末速 − 本球谷速，就是用户口径里的「这次掉速跌了多少」。
      // 首发没有上一球，跌幅即自身深度。
      lines.push(
        balls
          .map(
            (ball, i) =>
              `${ballMark(i)} 最低 ${velocity(ball.vmin)} · 跌深 ${velocity(
                ball.depth,
              )} · 跌幅 ${velocity(ball.drop)}`,
          )
          .join('   '),
      );
      // the target sits right next to the recovery time, as asked
      lines.push(
        `回速 ${balls
          .map((ball, i) => `${ballMark(i)} ${seconds(ball.recoveryMs)}`)
          .join(' ')} · 目标 ${velocity(event.target)} tick/s`,
      );
    } else {
      lines.push(`目标 ${velocity(event.target)} tick/s`);
    }
    const dutyText = Number.isFinite(event.dutyPeak)
      ? event.dutyPeak.toFixed(3)
      : '—';
    const peakMs = balls.reduce((best, ball) => {
      if (!Number.isFinite(ball.dutyPeakMs)) {
        return best;
      }
      return Number.isFinite(best)
        ? Math.max(best, ball.dutyPeakMs)
        : ball.dutyPeakMs;
    }, Number.NaN);
    const peakText = Number.isFinite(peakMs)
      ? `（持续 ${(peakMs / 1000).toFixed(3)} s）`
      : '';
    const overshootText = Number.isFinite(event.overshoot)
      ? event.overshoot.toFixed(0)
      : '—';
    lines.push(`峰值 duty ${dutyText}${peakText} · 超调 ${overshootText}`);
    return lines;
  }
  const settledText = Number.isFinite(event.settledMs)
    ? `起速 ${(event.settledMs / 1000).toFixed(3)} s`
    : '未稳定';
  const dutyText = Number.isFinite(event.dutyPeak)
    ? event.dutyPeak.toFixed(3)
    : '—';
  return [
    `${velocity(event.fromTarget)} → ${velocity(
      event.target,
    )} tick/s · ${settledText}`,
    `峰值 duty ${dutyText}`,
  ];
}

/**
 * Draws the fixed zoom of one detected event. Called once when the event is
 * complete; the card is never re-rendered afterwards, so detection cost stays
 * off the frame path.
 *
 * A drop card may hold several balls (shots fired faster than the wheel
 * recovers): every ball gets its own colour band, its own vmin line and its
 * own circled index, so the operator can tell them apart at a glance.
 */
export function drawEventChart(
  canvas: HTMLCanvasElement,
  event: FlywheelEvent,
  style: ChartStyle,
): void {
  const samples = event.samples;
  if (samples.length < 2) {
    drawChart(canvas, {
      series: [],
      xMin: 0,
      xMax: 1,
      style,
      emptyText: '取样中…',
    });
    return;
  }

  const ts: number[] = [];
  const targets: number[] = [];
  const currents: number[] = [];
  for (const sample of samples) {
    ts.push(sample.t);
    targets.push(sample.target);
    currents.push(sample.current);
  }

  const refLines: ChartReferenceLine[] = [
    { y: event.target, color: TARGET_COLOR, dashed: true },
    { y: event.target + event.band, color: BAND_COLOR, dashed: true },
    { y: event.target - event.band, color: BAND_COLOR, dashed: true },
  ];
  const spans: { from: number; to: number; color: string }[] = [];
  if (event.kind === 'drop' && event.balls.length > 0) {
    event.balls.forEach((ball, i) => {
      const color = ballColor(i);
      spans.push({
        from: ball.tStart,
        to: ball.tEnd,
        color: spanColor(color),
      });
      if (Number.isFinite(ball.vmin)) {
        refLines.push({
          y: ball.vmin,
          color,
          dashed: true,
          label: `${ballMark(i)} ${ball.vmin.toFixed(0)}`,
        });
      }
    });
  } else {
    spans.push({
      from: event.tStart,
      to: event.tEnd,
      color: spanColor(TARGET_COLOR),
    });
    if (Number.isFinite(event.vmin)) {
      refLines.push({
        y: event.vmin,
        color: ballColor(0),
        dashed: true,
        label: `谷值 ${event.vmin.toFixed(0)}`,
      });
    }
  }

  const annotations: string[] = [];
  if (event.kind === 'drop') {
    // how many balls this card holds, right above the plot
    const count = event.balls.length > 0 ? event.balls.length : 1;
    annotations.push(`掉速 ${count} 球 · ${dropVerdict(count)}`);
  }

  drawChart(canvas, {
    series: [
      { name: '目标', color: TARGET_COLOR, ts, vs: targets },
      { name: '当前', color: CURRENT_COLOR, ts, vs: currents },
    ],
    xMin: ts[0],
    xMax: ts[ts.length - 1],
    style,
    xTickFormat: signedTicks(event.tStart),
    refLines,
    spans,
    annotations,
  });
}
