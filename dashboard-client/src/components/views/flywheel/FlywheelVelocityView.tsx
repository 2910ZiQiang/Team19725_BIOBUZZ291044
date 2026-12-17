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
import { useCalibrationMode, useCalibrationShot } from '@/flywheel/calibration';
import {
  CURRENT_COLOR,
  LIVE_WINDOW_MS,
  SIDE_LABEL,
  TARGET_COLOR,
} from '@/flywheel/constants';
import { flywheelEngine } from '@/flywheel/engine';
import { formatVelocity } from '@/flywheel/format';
import type { FlywheelSide } from '@/flywheel/types';
import { useLatestValues } from '@/flywheel/useLatestValues';
import { useSessionState } from '@/flywheel/useSession';
import { colors, ThemeConsumer } from '@/hooks/useTheme';

import FlywheelCalibrationBody from './FlywheelCalibrationBody';

/** fixed window of the two live graphs (ms) */
export const FLYWHEEL_WINDOW_MS = LIVE_WINDOW_MS;

type FlywheelVelocityViewProps = BaseViewProps &
  BaseViewHeadingProps & {
    side: FlywheelSide;
  };

/**
 * Index of the first sample inside the live window that ends at `lastT`.
 * The window follows the DATA clock, never the wall clock, so a stopped stream
 * keeps showing its last second instead of scrolling out of the canvas.
 */
function windowStartIndex(series: { t: number[] }, lastT: number): number {
  const from = lastT - LIVE_WINDOW_MS;
  let low = 0;
  let high = series.t.length - 1;
  while (low < high) {
    const mid = (low + high) >> 1;
    if (series.t[mid] < from) {
      low = mid + 1;
    } else {
      high = mid;
    }
  }
  return low;
}

function FlywheelLiveChart({
  side,
  isDraggable,
  isUnlocked,
  isDarkMode,
}: FlywheelVelocityViewProps & { isDarkMode: boolean }) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const latest = useLatestValues(side);
  const session = useSessionState();
  const [calibrating, setCalibrating] = useCalibrationMode();
  const shot = useCalibrationShot();

  const style = useMemo<ChartStyle>(
    () => ({
      gridColor: isDarkMode ? colors.slate[500] : colors.gray[300],
      textColor: isDarkMode ? colors.slate[100] : colors.gray[900],
      fontSize: 12,
      padding: 10,
      maxTicks: 5,
    }),
    [isDarkMode],
  );

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (canvas === null) {
      return;
    }
    const series = flywheelEngine.series[side];
    const total = series.t.length;
    if (total < 2) {
      drawChart(canvas, {
        series: [],
        xMin: 0,
        xMax: 1,
        style,
        emptyText: '等待飞轮遥测…',
      });
      return;
    }
    const lastT = series.t[total - 1];
    const from = windowStartIndex(series, lastT);
    drawChart(canvas, {
      series: [
        {
          name: '目标',
          color: TARGET_COLOR,
          ts: series.t,
          vs: series.target,
          from,
        },
        {
          name: '当前',
          color: CURRENT_COLOR,
          ts: series.t,
          vs: series.current,
          from,
        },
      ],
      xMin: lastT - LIVE_WINDOW_MS,
      xMax: lastT,
      style,
      // x axis = milliseconds before the newest sample
      xTickFormat: (value) => `${((value - lastT) / 1000).toFixed(2)}s`,
      emptyText: '等待飞轮遥测…',
    });
  }, [side, style]);

  useEffect(() => {
    if (calibrating) {
      // 标定模式不画曲线：省掉订阅与每帧重绘
      return;
    }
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
  }, [calibrating, draw]);

  return (
    <BaseView className="flex flex-col overflow-auto" isUnlocked={isUnlocked}>
      <div className="flex">
        <BaseViewHeading isDraggable={isDraggable}>
          {SIDE_LABEL[side]} 目标/当前（1s 窗口）
        </BaseViewHeading>
        <BaseViewIcons>
          {calibrating ? null : (
            <span className="pr-1 text-sm">
              目标 {formatVelocity(latest.target)} · 当前{' '}
              {formatVelocity(latest.current)}
            </span>
          )}
          <label className="flex items-center pr-2 text-xs">
            <input
              type="checkbox"
              className="mr-1"
              checked={calibrating}
              onChange={(event) => setCalibrating(event.target.checked)}
            />
            标定
          </label>
        </BaseViewIcons>
      </div>
      <div className="px-4 pb-1 text-xs opacity-60">{session.label}</div>
      <BaseViewBody className="h-full">
        {calibrating ? (
          <FlywheelCalibrationBody side={side} shot={shot} />
        ) : (
          <AutoFitCanvas ref={canvasRef} onResize={draw} />
        )}
      </BaseViewBody>
    </BaseView>
  );
}

/**
 * Live 1 s window of one flywheel: target and current velocity in one graph.
 *
 * The data comes from the shared engine and the window ends at the newest
 * sample, so the graph keeps its last second when the opmode stops or the
 * robot disconnects. A frame whose flywheel caption was skipped is never
 * plotted: the curve keeps its last real value (or breaks across a long hole)
 * instead of diving to zero.
 *
 * A checkbox in the heading switches the card into 标定模式: the graph is
 * replaced by the three numbers of the newest `AimModelCalibrationSimple` shot
 * (pitch= / vTgt= / range=). The switch is per card and is not persisted.
 */
function FlywheelVelocityView(props: FlywheelVelocityViewProps) {
  return (
    <ThemeConsumer>
      {({ isDarkMode }) => <FlywheelLiveChart {...props} isDarkMode={isDarkMode} />}
    </ThemeConsumer>
  );
}

export default FlywheelVelocityView;
