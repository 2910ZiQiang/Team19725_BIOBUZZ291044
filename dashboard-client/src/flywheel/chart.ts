/**
 * Small dependency free canvas chart used by the flywheel views. It draws a
 * fixed x range (either the live 1 s window, the whole run, or one zoomed
 * event), a target/current pair of series, dashed reference lines and a shaded
 * event span.
 *
 * A NaN sample means "this packet did not carry the caption" (the robot sends
 * some captions only on selected frames to save bandwidth): it is skipped
 * instead of being plotted as 0, so the curve keeps the last real value across
 * the gap and never shows a fake plunge.
 *
 * The axis helpers below are copies of the module private helpers of
 * `views/GraphView/Graph.ts`, so both chart families use identical scaling.
 */

type ChartAxis = { min: number; max: number; spacing: number };

function niceNum(range: number, round: boolean): number {
  const exponent = Math.floor(Math.log10(range));
  const fraction = range / 10 ** exponent;
  let niceFraction: number;
  if (round) {
    if (fraction < 1.5) {
      niceFraction = 1;
    } else if (fraction < 3) {
      niceFraction = 2;
    } else if (fraction < 7) {
      niceFraction = 5;
    } else {
      niceFraction = 10;
    }
  } else if (fraction <= 1) {
    niceFraction = 1;
  } else if (fraction <= 2) {
    niceFraction = 2;
  } else if (fraction <= 5) {
    niceFraction = 5;
  } else {
    niceFraction = 10;
  }
  return niceFraction * 10 ** exponent;
}

export function getAxisScaling(
  min: number,
  max: number,
  maxTicks: number,
): ChartAxis {
  const span = max - min > 0 ? max - min : 1;
  const range = niceNum(span, false);
  const tickSpacing = niceNum(range / Math.max(1, maxTicks - 1), true);
  const niceMin = Math.floor(min / tickSpacing) * tickSpacing;
  const niceMax = (Math.floor(max / tickSpacing) + 1) * tickSpacing;
  return { min: niceMin, max: niceMax, spacing: tickSpacing };
}

export function formatTicks(tickValue: number, ticks: number[]): string {
  if (ticks.length < 2) {
    return `${tickValue}`;
  }
  let delta = ticks.length > 3 ? ticks[2] - ticks[1] : ticks[1] - ticks[0];
  if (Math.abs(delta) > 1 && tickValue !== Math.floor(tickValue)) {
    delta = tickValue - Math.floor(tickValue);
  }
  if (tickValue === 0) {
    return '0';
  }
  if (delta === 0 || !Number.isFinite(delta)) {
    return tickValue.toFixed(0);
  }
  const numDecimal = Math.max(
    Math.min(-Math.floor(Math.log10(Math.abs(delta))), 20),
    0,
  );
  return tickValue.toFixed(numDecimal);
}

function getTickValues(axis: ChartAxis): number[] {
  const count = Math.max(1, Math.round((axis.max - axis.min) / axis.spacing));
  const values: number[] = [];
  for (let i = 0; i <= count; i += 1) {
    values.push(axis.min + i * axis.spacing);
  }
  return values;
}

export function scale(
  value: number,
  fromLow: number,
  fromHigh: number,
  toLow: number,
  toHigh: number,
): number {
  const fraction = (toHigh - toLow) / (fromHigh - fromLow);
  return toLow + fraction * (value - fromLow);
}

export type ChartSeries = {
  name: string;
  color: string;
  ts: number[];
  vs: number[];
  /** first index to draw, skips the idle part before the flywheel starts */
  from?: number;
};

export type ChartReferenceLine = {
  y: number;
  color: string;
  label?: string;
  dashed?: boolean;
  /** side of the plot the label sits on (default right; the legend lives there) */
  labelAt?: 'left' | 'right';
};

export type ChartSpan = {
  from: number;
  to: number;
  color: string;
};

/**
 * A vertical marker at one instant of the x axis (used for the drop
 * compensation trigger). It is drawn with the chart's own x scale, so it follows
 * every pan / zoom / window change of the card instead of a second transform.
 */
export type ChartTimeMark = {
  /** epoch ms of the mark */
  t: number;
  color: string;
  /** default true: a vertical dashed line reads as "an event at this instant" */
  dashed?: boolean;
  /** default 1 */
  lineWidth?: number;
  /** default 1 */
  alpha?: number;
};

/** One legend key that is not a series (e.g. the dashed trigger line). */
export type ChartLegendItem = {
  name: string;
  color: string;
  dashed?: boolean;
};

export type ChartStyle = {
  gridColor: string;
  textColor: string;
  fontSize?: number;
  padding?: number;
  maxTicks?: number;
  lineWidth?: number;
  /**
   * Opaque plate drawn behind the reference-line labels. Several labels sit on
   * top of dashed lines and curves of their own colour (the duty peaks of a
   * burst all land near 1.0), and the digits become unreadable where the dashes
   * run through them; the plate cuts the background out from under the text.
   */
  backdrop?: string;
};

export type ChartOptions = {
  series: ChartSeries[];
  xMin: number;
  xMax: number;
  yMin?: number;
  yMax?: number;
  style: ChartStyle;
  xTickFormat?: (value: number) => string;
  refLines?: ChartReferenceLine[];
  spans?: ChartSpan[];
  /** vertical time markers (compensation trigger lines), drawn on top of the plot */
  timeMarks?: ChartTimeMark[];
  annotations?: string[];
  /** default true */
  legend?: boolean;
  /** extra legend keys appended after the series keys (trigger line, ...) */
  legendExtra?: ChartLegendItem[];
  emptyText?: string;
};

/**
 * A missing value (NaN) is not drawn: the polyline simply skips that sample, so
 * a frame that carries no caption never turns into a fake plunge to 0. Gaps
 * shorter than this are bridged by the straight line between the two real
 * neighbours; a longer gap breaks the line, because the value in between is
 * genuinely unknown.
 */
const GAP_CONNECT_MS = 500;

/** Number of finite points of a series (a NaN sample is a hole, not a value). */
function finiteCount(series: ChartSeries, from: number): number {
  let count = 0;
  for (let i = from; i < series.ts.length; i += 1) {
    if (Number.isFinite(series.ts[i]) && Number.isFinite(series.vs[i])) {
      count += 1;
    }
  }
  return count;
}

function drawSeries(
  ctx: CanvasRenderingContext2D,
  series: ChartSeries,
  xScale: (value: number) => number,
  yScale: (value: number) => number,
  plotWidth: number,
  lineWidth: number,
): void {
  const from = Math.max(0, series.from ?? 0);
  const total = series.ts.length;
  if (finiteCount(series, from) < 2) {
    return;
  }

  ctx.strokeStyle = series.color;
  ctx.lineWidth = lineWidth;
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';

  let hasPoint = false;
  let lastT = Number.NaN;
  const plot = (t: number, value: number) => {
    const x = xScale(t);
    const y = yScale(value);
    if (hasPoint && t - lastT <= GAP_CONNECT_MS) {
      ctx.lineTo(x, y);
    } else {
      if (hasPoint) {
        // long hole: finish the segment, the next one starts on its own
        ctx.stroke();
      }
      ctx.beginPath();
      ctx.moveTo(x, y);
      hasPoint = true;
    }
    lastT = t;
  };

  if (total - from > plotWidth * 2) {
    // pixel column min/max decimation: keeps single sample spikes visible
    let column = Number.NaN;
    let minValue = Number.POSITIVE_INFINITY;
    let maxValue = Number.NEGATIVE_INFINITY;
    let minT = 0;
    let maxT = 0;
    const flush = () => {
      if (!Number.isFinite(column)) {
        return;
      }
      if (minT <= maxT) {
        plot(minT, minValue);
        plot(maxT, maxValue);
      } else {
        plot(maxT, maxValue);
        plot(minT, minValue);
      }
    };
    for (let i = from; i < total; i += 1) {
      const t = series.ts[i];
      if (!Number.isFinite(t)) {
        continue;
      }
      const value = series.vs[i];
      if (!Number.isFinite(value)) {
        flush();
        column = Number.NaN;
        continue;
      }
      const nextColumn = Math.floor(xScale(t) / 2);
      if (nextColumn !== column) {
        flush();
        column = nextColumn;
        minValue = value;
        maxValue = value;
        minT = t;
        maxT = t;
      } else {
        if (value < minValue) {
          minValue = value;
          minT = t;
        }
        if (value > maxValue) {
          maxValue = value;
          maxT = t;
        }
      }
    }
    flush();
  } else {
    for (let i = from; i < total; i += 1) {
      const t = series.ts[i];
      if (!Number.isFinite(t)) {
        continue;
      }
      const value = series.vs[i];
      if (!Number.isFinite(value)) {
        continue;
      }
      plot(t, value);
    }
  }

  if (hasPoint) {
    ctx.stroke();
  }
}

function drawLegend(
  ctx: CanvasRenderingContext2D,
  series: ChartSeries[],
  plotRight: number,
  centerY: number,
  fontSize: number,
  extra: ChartLegendItem[] = [],
): void {
  const items: ChartLegendItem[] = series
    .filter((item) => item.ts.length > 1)
    .map((item) => ({ name: item.name, color: item.color }));
  for (const item of extra) {
    items.push(item);
  }
  if (items.length === 0) {
    return;
  }
  const keyLength = 16;
  const keyGap = 6;
  const itemGap = 12;
  const widths = items.map(
    (item) => keyLength + keyGap + ctx.measureText(item.name).width,
  );
  const totalWidth =
    widths.reduce((sum, width) => sum + width, 0) +
    itemGap * (items.length - 1);
  let cursor = plotRight - totalWidth;
  items.forEach((item, index) => {
    ctx.save();
    ctx.strokeStyle = item.color;
    ctx.lineWidth = item.dashed ? 1 : 2;
    if (item.dashed) {
      // the key must look like the line it advertises: dashed
      ctx.setLineDash([4, 3]);
    }
    ctx.beginPath();
    ctx.moveTo(cursor, centerY);
    ctx.lineTo(cursor + keyLength, centerY);
    ctx.stroke();
    ctx.restore();
    ctx.fillStyle = item.color;
    ctx.textAlign = 'left';
    ctx.fillText(item.name, cursor + keyLength + keyGap, centerY);
    cursor += widths[index] + itemGap;
  });
}

export function drawChart(
  canvas: HTMLCanvasElement,
  options: ChartOptions,
): void {
  const ctx = canvas.getContext('2d');
  if (!ctx) {
    return;
  }

  const dpr = window.devicePixelRatio || 1;
  const cssWidth = canvas.clientWidth || canvas.width / dpr;
  const cssHeight = canvas.clientHeight || canvas.height / dpr;
  if (cssWidth < 20 || cssHeight < 20) {
    return;
  }

  const pixelWidth = Math.max(1, Math.round(cssWidth * dpr));
  const pixelHeight = Math.max(1, Math.round(cssHeight * dpr));
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, cssWidth, cssHeight);

  const style = options.style;
  const fontSize = style.fontSize ?? 12;
  const padding = style.padding ?? 10;
  const maxTicks = style.maxTicks ?? 6;
  const lineWidth = style.lineWidth ?? 1.6;

  ctx.font = `${fontSize}px "Roboto", sans-serif`;
  ctx.textBaseline = 'middle';

  const xMin = Number.isFinite(options.xMin) ? options.xMin : 0;
  const xMax =
    Number.isFinite(options.xMax) && options.xMax > xMin
      ? options.xMax
      : xMin + 1;

  // ---- y range -----------------------------------------------------------
  let yLow = Number.isFinite(options.yMin ?? Number.NaN)
    ? (options.yMin as number)
    : Number.NaN;
  let yHigh = Number.isFinite(options.yMax ?? Number.NaN)
    ? (options.yMax as number)
    : Number.NaN;
  if (!Number.isFinite(yLow) || !Number.isFinite(yHigh)) {
    let low = Number.POSITIVE_INFINITY;
    let high = Number.NEGATIVE_INFINITY;
    const include = (value: number) => {
      low = Math.min(low, value);
      high = Math.max(high, value);
    };
    for (const series of options.series) {
      const from = Math.max(0, series.from ?? 0);
      for (let i = from; i < series.ts.length; i += 1) {
        if (Number.isFinite(series.ts[i]) && Number.isFinite(series.vs[i])) {
          include(series.vs[i]);
        }
      }
    }
    for (const line of options.refLines ?? []) {
      if (Number.isFinite(line.y)) {
        include(line.y);
      }
    }
    if (!Number.isFinite(yLow)) {
      yLow = Number.isFinite(low) ? low : 0;
    }
    if (!Number.isFinite(yHigh)) {
      yHigh = Number.isFinite(high) ? high : 0;
    }
    if (yLow === yHigh) {
      yLow = yLow - 1;
      yHigh = yHigh + 1;
    }
  }
  if (!(yHigh > yLow)) {
    yHigh = yLow + 1;
  }

  const fixedY =
    Number.isFinite(options.yMin ?? Number.NaN) &&
    Number.isFinite(options.yMax ?? Number.NaN);
  let yAxis = getAxisScaling(yLow, yHigh, maxTicks);
  if (fixedY && yHigh > yLow) {
    // an explicit window (e.g. the duty chart's -0.4 ... 1.2) is honoured
    // exactly instead of being widened to nice bounds, and the ticks are spread
    // evenly across it so both ends carry a label
    const steps = Math.max(1, maxTicks - 1);
    yAxis = {
      min: yLow,
      max: yHigh,
      spacing: (yHigh - yLow) / steps,
    };
  }
  const yTickValues = getTickValues(yAxis);
  const yTickLabels = yTickValues.map((value) =>
    formatTicks(value, yTickValues),
  );

  let yLabelWidth = 0;
  for (const label of yTickLabels) {
    yLabelWidth = Math.max(yLabelWidth, ctx.measureText(label).width);
  }

  const annotations = (options.annotations ?? []).filter(
    (line) => line.length > 0,
  );
  const lineHeight = fontSize + 3;
  const annotationsHeight =
    annotations.length > 0 ? annotations.length * lineHeight + 2 : 0;

  const plotLeft = padding + yLabelWidth + 8;
  const plotTop = padding + annotationsHeight;
  const plotRight = cssWidth - padding;
  const plotBottom = cssHeight - padding - fontSize - 6;
  const plotWidth = plotRight - plotLeft;
  const plotHeight = plotBottom - plotTop;
  if (plotWidth < 30 || plotHeight < 24) {
    return;
  }

  const xScale = (value: number) =>
    scale(value, xMin, xMax, plotLeft, plotRight);
  const yScale = (value: number) =>
    scale(value, yAxis.min, yAxis.max, plotBottom, plotTop);

  // ---- annotations and legend -------------------------------------------
  ctx.fillStyle = style.textColor;
  ctx.textAlign = 'left';
  annotations.forEach((line, index) => {
    ctx.fillText(line, padding, padding + index * lineHeight + fontSize / 2);
  });
  if (options.legend !== false) {
    drawLegend(
      ctx,
      options.series,
      plotRight,
      padding + fontSize / 2,
      fontSize,
      options.legendExtra,
    );
  }

  // ---- event spans -------------------------------------------------------
  for (const span of options.spans ?? []) {
    const from = Math.max(plotLeft, xScale(span.from));
    const to = Math.min(plotRight, xScale(span.to));
    if (to <= from) {
      continue;
    }
    ctx.fillStyle = span.color;
    ctx.fillRect(from, plotTop, to - from, plotHeight);
  }

  // ---- grid --------------------------------------------------------------
  const xTickCount = 5;
  ctx.strokeStyle = style.gridColor;
  ctx.lineWidth = 1;
  for (let i = 0; i < xTickCount; i += 1) {
    const x = plotLeft + (plotWidth * i) / (xTickCount - 1);
    ctx.beginPath();
    ctx.moveTo(x, plotTop);
    ctx.lineTo(x, plotBottom);
    ctx.stroke();
  }
  for (const value of yTickValues) {
    const y = yScale(value);
    if (y < plotTop - 0.5 || y > plotBottom + 0.5) {
      continue;
    }
    ctx.beginPath();
    ctx.moveTo(plotLeft, y);
    ctx.lineTo(plotRight, y);
    ctx.stroke();
  }

  // ---- axis labels -------------------------------------------------------
  ctx.fillStyle = style.textColor;
  ctx.textAlign = 'right';
  yTickValues.forEach((value, index) => {
    ctx.fillText(yTickLabels[index], plotLeft - 6, yScale(value));
  });

  const xTickFormat =
    options.xTickFormat ??
    ((value: number) => `${((value - xMin) / 1000).toFixed(1)}`);
  for (let i = 0; i < xTickCount; i += 1) {
    if (i === 0) {
      ctx.textAlign = 'left';
    } else if (i === xTickCount - 1) {
      ctx.textAlign = 'right';
    } else {
      ctx.textAlign = 'center';
    }
    const value = xMin + ((xMax - xMin) * i) / (xTickCount - 1);
    const x = plotLeft + (plotWidth * i) / (xTickCount - 1);
    ctx.fillText(xTickFormat(value), x, plotBottom + fontSize / 2 + 5);
  }

  // ---- reference lines ---------------------------------------------------
  // Labels are collected first and placed afterwards: several lines can sit at
  // (nearly) the same height -- a run of saturated duty peaks does exactly that
  // -- and stacking them in drawing order used to let them overlap, because a
  // nudge only knew about the single label drawn before it.
  type PendingLabel = {
    top: number;
    label: string;
    color: string;
    onLeft: boolean;
  };
  const pending: PendingLabel[] = [];
  for (const line of options.refLines ?? []) {
    if (!Number.isFinite(line.y)) {
      continue;
    }
    const y = yScale(line.y);
    if (y < plotTop - 1 || y > plotBottom + 1) {
      continue;
    }
    ctx.save();
    ctx.strokeStyle = line.color;
    ctx.lineWidth = 1;
    if (line.dashed) {
      ctx.setLineDash([4, 3]);
    }
    ctx.beginPath();
    ctx.moveTo(plotLeft, y);
    ctx.lineTo(plotRight, y);
    ctx.stroke();
    ctx.restore();
    if (line.label) {
      pending.push({
        top: y - fontSize / 2 - 1,
        label: line.label,
        color: line.color,
        onLeft: line.labelAt === 'left',
      });
    }
  }

  // Each side is a column: sorted by height, pushed down one row whenever the
  // next label would touch the previous one. A column that runs past the bottom
  // is lifted back inside as a whole, so a label never spills out of the plot.
  const minGap = fontSize + 3;
  const columnTop = plotTop + fontSize / 2;
  const columnBottom = plotBottom - fontSize / 2;
  for (const onLeft of [true, false]) {
    const column = pending
      .filter((item) => item.onLeft === onLeft)
      .sort((a, b) => a.top - b.top);
    let previous = Number.NaN;
    for (const item of column) {
      item.top = Math.max(
        item.top,
        Number.isFinite(previous) ? previous + minGap : columnTop,
      );
      previous = item.top;
    }
    if (column.length > 0) {
      const overflow = column[column.length - 1].top - columnBottom;
      if (overflow > 0) {
        const lift = Math.min(overflow, column[0].top - columnTop);
        for (const item of column) {
          item.top -= lift;
        }
      }
    }
  }
  // ---- series ------------------------------------------------------------
  ctx.save();
  ctx.beginPath();
  ctx.rect(plotLeft, plotTop, plotWidth, plotHeight);
  ctx.clip();
  for (const series of options.series) {
    drawSeries(ctx, series, xScale, yScale, plotWidth, lineWidth);
  }
  ctx.restore();

  // ---- vertical time marks ----------------------------------------------
  // Drawn ON TOP of the curves (the compensation trigger is the instant the
  // operator curses the wheel about) but still inside the plot clip, so a mark
  // whose t sits outside [xMin, xMax] can never spill into the labels. The lines
  // reuse `xScale`, which is the whole point: they have to move with the window
  // and the zoom of the card instead of owning a second transform.
  const timeMarks = options.timeMarks ?? [];
  if (timeMarks.length > 0) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(plotLeft, plotTop, plotWidth, plotHeight);
    ctx.clip();
    let lastX = Number.NaN;
    for (const mark of timeMarks) {
      if (!Number.isFinite(mark.t)) {
        continue;
      }
      const x = xScale(mark.t);
      // a burst that triggers several times inside one pixel column is one
      // line: redrawing it would only darken the dash pattern
      if (Number.isFinite(lastX) && Math.abs(x - lastX) < 0.5) {
        continue;
      }
      lastX = x;
      ctx.save();
      ctx.globalAlpha = mark.alpha ?? 1;
      ctx.strokeStyle = mark.color;
      ctx.lineWidth = mark.lineWidth ?? 1;
      if (mark.dashed !== false) {
        ctx.setLineDash([4, 3]);
      }
      ctx.beginPath();
      ctx.moveTo(x, plotTop);
      ctx.lineTo(x, plotBottom);
      ctx.stroke();
      ctx.restore();
    }
    ctx.restore();
  }

  // ---- reference-line labels ---------------------------------------------
  // Drawn after the curves, not before: a label belongs on top of the plot.
  // When it was painted first, every series stroke ran straight through the
  // digits -- the duty peaks of a burst all sit near 1.0, so the labels landed
  // on both the dashes and the kS/FF lines and became unreadable.
  //
  // Readability comes from a halo (the text is stroked in the card background
  // colour before it is filled), not from a filled plate: a plate hides the
  // curve underneath, a halo only eats the two pixels around each glyph.
  const halo = style.backdrop;
  if (halo) {
    ctx.strokeStyle = halo;
    ctx.lineWidth = 3;
    ctx.lineJoin = 'round';
  }
  ctx.textAlign = 'left';
  for (const item of pending) {
    const width = ctx.measureText(item.label).width;
    const x = item.onLeft ? plotLeft + 4 : plotRight - 4 - width;
    if (halo) {
      ctx.strokeText(item.label, x, item.top);
    }
    ctx.fillStyle = item.color;
    ctx.fillText(item.label, x, item.top);
  }

  // ---- empty state -------------------------------------------------------
  const hasData = options.series.some(
    (series) => finiteCount(series, Math.max(0, series.from ?? 0)) >= 2,
  );
  if (!hasData && options.emptyText) {
    ctx.fillStyle = style.textColor;
    ctx.globalAlpha = 0.65;
    ctx.textAlign = 'center';
    ctx.fillText(
      options.emptyText,
      plotLeft + plotWidth / 2,
      plotTop + plotHeight / 2,
    );
    ctx.globalAlpha = 1;
  }
}
