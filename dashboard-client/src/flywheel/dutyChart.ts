import { drawChart } from './chart';
import type { ChartSeries, ChartStyle } from './chart';
import { DUTY_FF_COLOR, DUTY_I_COLOR, DUTY_KS_COLOR, DUTY_P_COLOR, SPAN_COLOR } from './constants';
import type { FlywheelEvent } from './types';

/**
 * Duty composition lines (feed-forward + PID). The robot publishes the four
 * terms of the unclamped controller output; their sum is the requested duty,
 * while `power` is what actually reached the motor after clamping.
 */
export const DUTY_PARTS: { key: 'dutyKs' | 'dutyFf' | 'dutyP' | 'dutyI'; name: string; color: string }[] = [
  { key: 'dutyKs', name: 'kS', color: DUTY_KS_COLOR },
  { key: 'dutyFf', name: 'FF', color: DUTY_FF_COLOR },
  { key: 'dutyP', name: 'P', color: DUTY_P_COLOR },
  { key: 'dutyI', name: 'I', color: DUTY_I_COLOR },
];

/** True when at least one sample of the event carries a duty decomposition. */
export function hasDutyParts(event: FlywheelEvent): boolean {
  return event.samples.some((sample) => Number.isFinite(sample.dutyKs) || Number.isFinite(sample.dutyFf)
    || Number.isFinite(sample.dutyP) || Number.isFinite(sample.dutyI));
}

/**
 * Draws the duty (motor power) zoom of one drop event. `showParts` adds the
 * feed-forward / PID decomposition lines in their own colors.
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
    drawChart(canvas, { series: [], xMin: 0, xMax: 1, style, emptyText: '该事件未上报 duty' });
    return;
  }

  const ts: number[] = [];
  const duty: number[] = [];
  const parts: Record<string, number[]> = { dutyKs: [], dutyFf: [], dutyP: [], dutyI: [] };
  for (const sample of samples) {
    ts.push(sample.t);
    duty.push(sample.duty);
    for (const part of DUTY_PARTS) {
      parts[part.key].push(sample[part.key]);
    }
  }

  const series: ChartSeries[] = [{ name: 'duty', color: dutyColor, ts, vs: duty }];
  if (showParts) {
    for (const part of DUTY_PARTS) {
      series.push({ name: part.name, color: part.color, ts, vs: parts[part.key] });
    }
  }

  drawChart(canvas, {
    series,
    xMin: ts[0],
    xMax: ts[ts.length - 1],
    style,
    xTickFormat: (value) => `${((value - event.tStart) / 1000).toFixed(2)}s`,
    spans: [{ from: event.tStart, to: event.tEnd, color: SPAN_COLOR }],
    legend: true,
  });
}
