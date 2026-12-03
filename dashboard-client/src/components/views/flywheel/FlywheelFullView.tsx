import React, { useCallback, useEffect, useMemo, useRef } from 'react';

import AutoFitCanvas from '@/components/Canvas/AutoFitCanvas';
import BaseView, {
  BaseViewBody,
  BaseViewHeading,
  BaseViewHeadingProps,
  BaseViewIcons,
  BaseViewProps,
} from '@/components/views/BaseView';
import { drawChart } from '@/flywheel/chart';
import type { ChartStyle } from '@/flywheel/chart';
import {
  CURRENT_COLOR,
  SIDE_LABEL,
  TARGET_COLOR,
} from '@/flywheel/constants';
import { flywheelEngine } from '@/flywheel/engine';
import { formatElapsed, formatVelocity } from '@/flywheel/format';
import type { FlywheelSide } from '@/flywheel/types';
import { useLatestValues } from '@/flywheel/useLatestValues';
import { useSessionState } from '@/flywheel/useSession';
import { colors, ThemeConsumer } from '@/hooks/useTheme';

type FlywheelFullViewProps = BaseViewProps &
  BaseViewHeadingProps & {
    side: FlywheelSide;
  };

function FlywheelFullChart({
  side,
  isDraggable,
  isUnlocked,
  isDarkMode,
}: FlywheelFullViewProps & { isDarkMode: boolean }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const latest = useLatestValues(side);
  const session = useSessionState();

  const style = useMemo<ChartStyle>(
    () => ({
      gridColor: isDarkMode ? colors.slate[500] : colors.gray[300],
      textColor: isDarkMode ? colors.slate[100] : colors.gray[900],
      fontSize: 12,
      padding: 10,
      maxTicks: 6,
    }),
    [isDarkMode],
  );

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (canvas === null) {
      return;
    }
    const series = flywheelEngine.series[side];
    const start = flywheelEngine.firstActiveIndex(side);
    const total = series.t.length;
    if (total - start < 2) {
      drawChart(canvas, {
        series: [],
        xMin: 0,
        xMax: 1,
        style,
        emptyText: '等待飞轮遥测…',
      });
      return;
    }
    const t0 = series.t[start];
    const t1 = series.t[total - 1];
    if (!Number.isFinite(t0) || !Number.isFinite(t1)) {
      return;
    }
    drawChart(canvas, {
      series: [
        {
          name: '目标',
          color: TARGET_COLOR,
          ts: series.t,
          vs: series.target,
          from: start,
        },
        {
          name: '当前',
          color: CURRENT_COLOR,
          ts: series.t,
          vs: series.current,
          from: start,
        },
      ],
      xMin: t0,
      xMax: Math.max(t1, t0 + 1000),
      style,
      // x axis = seconds since the flywheel started spinning
      xTickFormat: (value) => `${((value - t0) / 1000).toFixed(1)}s`,
      emptyText: '等待飞轮遥测…',
    });
  }, [side, style]);

  useEffect(() => {
    let frame = 0;
    const schedule = () => {
      if (frame !== 0) {
        return;
      }
      frame = window.requestAnimationFrame(() => {
        frame = 0;
        draw();
      });
    };
    const unsubscribe = flywheelEngine.subscribe(schedule);
    schedule();
    return () => {
      unsubscribe();
      if (frame !== 0) {
        window.cancelAnimationFrame(frame);
      }
    };
  }, [draw]);

  const firstT = flywheelEngine.firstActiveT(side);
  const elapsed =
    Number.isFinite(firstT) && Number.isFinite(flywheelEngine.lastT)
      ? flywheelEngine.lastT - firstT
      : Number.NaN;

  return (
    <BaseView className="flex flex-col overflow-auto" isUnlocked={isUnlocked}>
      <div className="flex">
        <BaseViewHeading isDraggable={isDraggable}>
          {SIDE_LABEL[side]} 全时间 目标/当前
        </BaseViewHeading>
        <BaseViewIcons>
          <span className="pr-1 text-sm">
            目标 {formatVelocity(latest.target)} · 当前{' '}
            {formatVelocity(latest.current)} · 已记录 {formatElapsed(elapsed)}
          </span>
        </BaseViewIcons>
      </div>
      <div className="px-4 pb-1 text-xs opacity-60">{session.label}</div>
      <BaseViewBody className="h-full">
        <AutoFitCanvas ref={canvasRef} onResize={draw} />
      </BaseViewBody>
    </BaseView>
  );
}

/** Whole-run target/current chart of one flywheel (from spin-up to now). */
function FlywheelFullView(props: FlywheelFullViewProps) {
  return (
    <ThemeConsumer>
      {({ isDarkMode }) => <FlywheelFullChart {...props} isDarkMode={isDarkMode} />}
    </ThemeConsumer>
  );
}

export default FlywheelFullView;
