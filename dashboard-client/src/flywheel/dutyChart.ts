import { drawChart } from './chart';
import type { ChartReferenceLine, ChartSeries, ChartStyle } from './chart';
import {
  DUTY_FF_COLOR,
  DUTY_I_COLOR,
  DUTY_KS_COLOR,
  DUTY_P_COLOR,
} from './constants';
import { ballColor, ballMark, spanColor, triggerLegendMarks, triggerMarks } from './eventChart';
import type { FlywheelEvent } from './types';

/**
 * Duty composition lines (feed-forward + PID). The robot publishes the four
 * terms of the unclamped controller output; their sum is the requested duty,
 * while `power` is what actually reached the motor after clamping.
 */
export const DUTY_PARTS: {
  key: 'dutyKs' | 'dutyFf' | 'dutyP' | 'dutyI';
  name: string;
  color: string;
}[] = [
  { key: 'dutyKs', name: 'kS', color: DUTY_KS_COLOR },
  { key: 'dutyFf', name: 'FF', color: DUTY_FF_COLOR },
  { key: 'dutyP', name: 'P', color: DUTY_P_COLOR },
  { key: 'dutyI', name: 'I', color: DUTY_I_COLOR },
];

/** Fixed vertical window of the duty chart: -0.4 ... 1.2 (user requirement). */
export const DUTY_Y_MIN = -0.4;
export const DUTY_Y_MAX = 1.2;

/** True when at least one sample of the event carries a duty decomposition. */
export function hasDutyParts(event: FlywheelEvent): boolean {
  return event.samples.some(
    (sample) =>
      Number.isFinite(sample.dutyKs) ||
      Number.isFinite(sample.dutyFf) ||
      Number.isFinite(sample.dutyP) ||
      Number.isFinite(sample.dutyI),
  );
}

/**
 * Draws the duty (motor power) zoom of one drop event. `showParts` adds the
 * feed-forward / PID decomposition lines in their own colors.
 *
 * A group with several balls gets the same per-ball colour bands and circled
 * indices as the velocity card, so both charts can be read side by side.
 *
 * Drawn once per event when the card is created and again only on resize, so
 * the whole section costs nothing on the frame path.
 */
export function drawDutyChart(
  canvas: HTMLCanvasElement,
  event: FlywheelEvent,
  style: ChartStyle,
  showParts: boolean,
  dutyColor: string,
): void {
  const samples = event.samples;
  const hasDuty = samples.some((sample) => Number.isFinite(sample.duty));
  if (samples.length < 2 || !hasDuty) {
    drawChart(canvas, {
      series: [],
      xMin: 0,
      xMax: 1,
      style,
      emptyText: '该事件未上报 duty',
    });
    return;
  }

  const ts: number[] = [];
  const duty: number[] = [];
  const parts: Record<string, number[]> = {
    dutyKs: [],
    dutyFf: [],
    dutyP: [],
    dutyI: [],
  };
  for (const sample of samples) {
    ts.push(sample.t);
    duty.push(sample.duty);
    for (const part of DUTY_PARTS) {
      parts[part.key].push(sample[part.key]);
    }
  }

  const series: ChartSeries[] = [
    { name: 'duty', color: dutyColor, ts, vs: duty },
  ];
  if (showParts) {
    for (const part of DUTY_PARTS) {
      series.push({
        name: part.name,
        color: part.color,
        ts,
        vs: parts[part.key],
      });
    }
  }

  const spans: { from: number; to: number; color: string }[] = [];
  const refLines: ChartReferenceLine[] = [];
  if (event.balls.length > 0) {
    event.balls.forEach((ball, i) => {
      spans.push({
        from: ball.tStart,
        to: ball.tEnd,
        color: spanColor(ballColor(i)),
      });
      if (Number.isFinite(ball.dutyPeak)) {
        const held = Number.isFinite(ball.dutyPeakMs)
          ? `（${(ball.dutyPeakMs / 1000).toFixed(2)} s）`
          : '';
        refLines.push({
          y: ball.dutyPeak,
          color: ballColor(i),
          dashed: true,
          label: `${ballMark(i)} 峰值 ${ball.dutyPeak.toFixed(3)}${held}`,
          labelAt: 'left',
        });
      }
    });
  } else {
    spans.push({
      from: event.tStart,
      to: event.tEnd,
      color: spanColor(DUTY_KS_COLOR),
    });
    if (Number.isFinite(event.dutyPeak)) {
      refLines.push({
        y: event.dutyPeak,
        color: DUTY_KS_COLOR,
        dashed: true,
        label: `峰值 ${event.dutyPeak.toFixed(3)}`,
      });
    }
  }

  drawChart(canvas, {
    series,
    xMin: ts[0],
    xMax: ts[ts.length - 1],
    yMin: DUTY_Y_MIN,
    yMax: DUTY_Y_MAX,
    style,
    xTickFormat: (value) => `${((value - event.tStart) / 1000).toFixed(2)}s`,
    spans,
    refLines,
    // 与事件卡同一套触发时刻，两张卡才能上下对齐着看
    timeMarks: triggerMarks(event),
    legend: true,
    legendExtra: triggerLegendMarks(event),
  });
}
