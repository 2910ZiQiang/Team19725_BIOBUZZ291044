import { drawChart } from './chart';
import type { ChartReferenceLine, ChartStyle } from './chart';
import { BAND_COLOR, CURRENT_COLOR, SPAN_COLOR, TARGET_COLOR, VMIN_COLOR } from './constants';
import type { FlywheelEvent } from './types';

function signedTicks(startT: number) {
  return (value: number) => `${((value - startT) / 1000).toFixed(2)}s`;
}

/** Builds the annotation rows of one event card (kept short, two lines max). */
export function describeEvent(event: FlywheelEvent): string[] {
  if (event.kind === 'drop') {
    const percent = event.target > 0 ? (100 * event.depth) / event.target : Number.NaN;
    const depthText = Number.isFinite(event.depth) ? `${event.depth.toFixed(0)} (${percent.toFixed(1)}%)` : '—';
    const recoveryText = Number.isFinite(event.recoveryMs) ? `${(event.recoveryMs / 1000).toFixed(3)} s` : '未回速';
    const dutyText = Number.isFinite(event.dutyPeak) ? event.dutyPeak.toFixed(3) : '—';
    const overshootText = Number.isFinite(event.overshoot) ? `${event.overshoot.toFixed(0)}` : '—';
    return [`跌深 ${depthText} · 回速 ${recoveryText}`, `峰值 duty ${dutyText} · 超调 ${overshootText}`];
  }
  const settledText = Number.isFinite(event.settledMs) ? `起速 ${(event.settledMs / 1000).toFixed(3)} s` : '未稳定';
  const dutyText = Number.isFinite(event.dutyPeak) ? event.dutyPeak.toFixed(3) : '—';
  return [`${event.fromTarget.toFixed(0)} → ${event.target.toFixed(0)} tick/s · ${settledText}`, `峰值 duty ${dutyText}`];
}

/**
 * Draws the fixed zoom of one detected event. Called once when the event is
 * complete; the card is never re-rendered afterwards, so detection cost stays
 * off the frame path.
 */
export function drawEventChart(canvas: HTMLCanvasElement, event: FlywheelEvent, style: ChartStyle): void {
  const samples = event.samples;
  if (samples.length < 2) {
    drawChart(canvas, { series: [], xMin: 0, xMax: 1, style, emptyText: '取样中…' });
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
  if (Number.isFinite(event.vmin)) {
    refLines.push({ y: event.vmin, color: VMIN_COLOR, dashed: true, label: `谷值 ${event.vmin.toFixed(0)}` });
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
    spans: [{ from: event.tStart, to: event.tEnd, color: SPAN_COLOR }],
  });
}
