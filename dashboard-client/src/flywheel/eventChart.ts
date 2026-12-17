import { drawChart } from './chart';
import type {
  ChartLegendItem,
  ChartReferenceLine,
  ChartStyle,
  ChartTimeMark,
} from './chart';
import {
  BALL_COLORS,
  BALL_SPAN_ALPHA,
  BAND_COLOR,
  CURRENT_COLOR,
  TARGET_COLOR,
  TRIGGER_ALPHA,
  TRIGGER_COLOR,
  TRIGGER_LABEL,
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
 * 掉速补偿被触发的时刻列表 —— 事件卡与 duty 卡上的红色纵向虚线画在这里。
 *
 * 数据来源按优先级：
 *
 * 1. **机器人端真值**：`shooterSmall drop events`（只有
 *    `Shooter.telemetryDetailed` 打开时才发）。机器人侧状态机在判据
 *    `目标 − 当前 > 80 tick/s` 成立的那一帧就把补偿做掉并让计数器 +1，所以
 *    「计数器自增的那一帧」就是补偿真正发生的时刻，误差不超过一个遥测周期
 *    （约 20 ms）。只要窗口里看得到自增，就用它。
 *
 * 2. **退化锚点 `tStart`**：计数器整条通道缺失（detailed 没开、大飞轮目前固定
 *    MODE1 不发这些键），或这段窗口里一次自增都没看到，就退化为每个球的
 *    `tStart`。Dashboard 的 `tStart` 是判据 R2 定义的**最深点（谷底）**，而机器人
 *    在误差刚越过 80 tick/s 时触发，实际比谷底早约 0.06~0.12 s；现有遥测里拿不到
 *    更靠近触发点的锚，`tStart` 就是最接近的那一个。整卡统一用同一种来源，两张卡
 *    才能横向对照，所以不做「部分球用真值、部分球用谷底」的混合。
 *
 * 同一时刻只保留一条线：连发时多个球可能落在同一像素列，重复画只会让虚线更脏。
 */
export function triggerTimes(event: FlywheelEvent): number[] {
  if (event.kind !== 'drop') {
    return [];
  }

  const counterT: number[] = [];
  const counter: number[] = [];
  for (const sample of event.samples) {
    if (Number.isFinite(sample.dropEvents)) {
      counterT.push(sample.t);
      counter.push(sample.dropEvents);
    }
  }
  // 第一帧没有参照值，只能从第二帧开始比较；计数器是单调不减的累计量
  const fromCounter: number[] = [];
  for (let i = 1; i < counter.length; i += 1) {
    if (counter[i] > counter[i - 1]) {
      fromCounter.push(counterT[i]);
    }
  }

  const times = fromCounter.length > 0
    ? fromCounter
    : event.balls.length > 0
      ? event.balls.map((ball) => ball.tStart)
      : [event.tStart];

  const unique: number[] = [];
  for (const t of times) {
    if (!Number.isFinite(t)) {
      continue;
    }
    if (unique.some((other) => Math.abs(other - t) < 1)) {
      continue;
    }
    unique.push(t);
  }
  return unique.sort((a, b) => a - b);
}

/** 补偿触发线的绘制参数（颜色 / 虚线 / 透明度集中在这里，两张卡共用）。 */
export function triggerMarks(event: FlywheelEvent): ChartTimeMark[] {
  return triggerTimes(event).map((t) => ({
    t,
    color: TRIGGER_COLOR,
    dashed: true,
    lineWidth: 1,
    alpha: TRIGGER_ALPHA,
  }));
}

/** 图例里的「补偿触发」示例键；没有线时返回空数组，免得图例撒谎。 */
export function triggerLegendMarks(event: FlywheelEvent): ChartLegendItem[] {
  if (triggerTimes(event).length === 0) {
    return [];
  }
  return [{ name: TRIGGER_LABEL, color: TRIGGER_COLOR, dashed: true }];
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
    timeMarks: triggerMarks(event),
    annotations,
    legendExtra: triggerLegendMarks(event),
  });
}
