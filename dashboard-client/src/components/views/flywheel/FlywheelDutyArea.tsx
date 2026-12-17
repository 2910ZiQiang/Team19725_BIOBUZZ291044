import React, { useCallback, useEffect, useMemo, useRef } from 'react';

import AutoFitCanvas from '@/components/Canvas/AutoFitCanvas';
import BaseView, {
  BaseViewBody,
  BaseViewHeading,
  BaseViewIcons,
} from '@/components/views/BaseView';
import type { ChartStyle } from '@/flywheel/chart';
import {
  DUTY_COLOR_DARK,
  DUTY_COLOR_LIGHT,
  MAX_EVENT_CARDS,
  SIDE_LABEL,
} from '@/flywheel/constants';
import { drawDutyChart, hasDutyParts } from '@/flywheel/dutyChart';
import { ballMark, dropVerdict } from '@/flywheel/eventChart';
import { flywheelEngine } from '@/flywheel/engine';
import {
  EVENT_KIND_LABEL,
  formatClock,
  formatElapsed,
} from '@/flywheel/format';
import type { FlywheelEvent } from '@/flywheel/types';
import { useDutyChartVisible } from '@/flywheel/useDutyChartVisible';
import { useEngineTick } from '@/flywheel/useEngineTick';
import { FLYWHEEL_VERSION_LABEL } from '@/flywheel/version';
import { colors, ThemeConsumer } from '@/hooks/useTheme';

type DutyTileProps = {
  event: FlywheelEvent;
  style: ChartStyle;
  relativeT: number;
  showParts: boolean;
  dutyColor: string;
};

/**
 * Duty zoom of one drop event. Like the event cards it is drawn once when the
 * event completes (and on resize), never per frame.
 */
function FlywheelDutyTile({
  event,
  style,
  relativeT,
  showParts,
  dutyColor,
}: DutyTileProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (canvas === null) {
      return;
    }
    drawDutyChart(canvas, event, style, showParts, dutyColor);
  }, [event, style, showParts, dutyColor]);

  useEffect(() => {
    draw();
  }, [draw]);

  return (
    <div className="flex flex-col rounded border border-gray-200 p-2 dark:border-slate-700">
      <div className="flex items-baseline justify-between gap-2">
        <span className="text-sm font-medium">
          duty · {EVENT_KIND_LABEL[event.kind]}
        </span>
        <span className="text-xs opacity-70">
          {SIDE_LABEL[event.side]} · {formatClock(event.tStart)} · 开转后{' '}
          {formatElapsed(relativeT)}
        </span>
      </div>
      <div className="mt-1">
        <AutoFitCanvas
          ref={canvasRef}
          onResize={draw}
          containerHeight="120px"
        />
      </div>
      <div className="mt-1 text-xs leading-5 opacity-80">
        <div>
          掉速 {event.balls.length > 0 ? event.balls.length : 1} 球 ·{' '}
          {dropVerdict(event.balls.length > 0 ? event.balls.length : 1)} · 目标{' '}
          {Number.isFinite(event.target) ? event.target.toFixed(0) : '—'} tick/s
        </div>
        {(event.balls.length > 0 ? event.balls : []).map((ball, index) => (
          <div key={index}>
            {ballMark(index)} 回速{' '}
            {Number.isFinite(ball.recoveryMs)
              ? `${(ball.recoveryMs / 1000).toFixed(3)} s`
              : '未回速'}{' '}
            · 峰值{' '}
            {Number.isFinite(ball.dutyPeak) ? ball.dutyPeak.toFixed(3) : '—'}
            {Number.isFinite(ball.dutyPeakMs)
              ? `（持续 ${(ball.dutyPeakMs / 1000).toFixed(2)} s）`
              : ''}
          </div>
        ))}
        {event.balls.length === 0 ? (
          <div>
            回速{' '}
            {Number.isFinite(event.recoveryMs)
              ? `${(event.recoveryMs / 1000).toFixed(3)} s`
              : '未回速'}{' '}
            · 峰值{' '}
            {Number.isFinite(event.dutyPeak) ? event.dutyPeak.toFixed(3) : '—'}
          </div>
        ) : null}
      </div>
    </div>
  );
}

type DutyGridProps = {
  events: FlywheelEvent[];
  style: ChartStyle;
  showParts: boolean;
  dutyColor: string;
};

function DutyGrid({ events, style, showParts, dutyColor }: DutyGridProps) {
  return (
    <div className="grid grid-cols-1 gap-2 md:grid-cols-2 xl:grid-cols-3">
      {events.map((event) => (
        <FlywheelDutyTile
          key={event.id}
          event={event}
          style={style}
          showParts={showParts}
          dutyColor={dutyColor}
          relativeT={event.tStart - flywheelEngine.firstActiveT(event.side)}
        />
      ))}
    </div>
  );
}

type ThemedDutyGridProps = Omit<DutyGridProps, 'style' | 'dutyColor'> & {
  isDarkMode: boolean;
};

function ThemedDutyGrid({ isDarkMode, ...gridProps }: ThemedDutyGridProps) {
  const style = useMemo<ChartStyle>(
    () => ({
      gridColor: isDarkMode ? colors.slate[500] : colors.gray[300],
      textColor: isDarkMode ? colors.slate[100] : colors.gray[900],
      backdrop: isDarkMode ? colors.slate[900] : colors.white,
      fontSize: 11,
      padding: 8,
      maxTicks: 5,
    }),
    [isDarkMode],
  );
  return (
    <DutyGrid
      {...gridProps}
      style={style}
      dutyColor={isDarkMode ? DUTY_COLOR_DARK : DUTY_COLOR_LIGHT}
    />
  );
}

/**
 * Section below the event cards: the duty (motor power) zoom of every drop
 * event, optionally with the feed-forward / PID decomposition. The card set is
 * exactly the one of the event section (newest 15, newest first) so a card here
 * always has its velocity twin above it.
 */
function FlywheelDutyArea() {
  useEngineTick(250);
  const [visible, setVisible] = useDutyChartVisible();
  const [showParts, setShowParts] = React.useState(true);

  const drops = flywheelEngine.events.filter(
    (event) =>
      event.complete && event.kind === 'drop' && event.samples.length > 1,
  );
  const events = drops.slice(-MAX_EVENT_CARDS).reverse();
  const withParts = events.some(hasDutyParts);

  return (
    <BaseView className="flex flex-col overflow-auto">
      <div className="flex">
        <BaseViewHeading>
          掉速期 duty 放大图（占空比 · 前馈 + PID）
        </BaseViewHeading>
        <BaseViewIcons>
          <span className="pr-2 text-sm">
            {visible ? `${events.length} 张` : '已关闭'}
          </span>
          <span className="pr-2 text-xs opacity-60">
            {FLYWHEEL_VERSION_LABEL}
          </span>
          {withParts ? (
            <label className="flex items-center pr-2 text-xs">
              <input
                type="checkbox"
                className="mr-1"
                checked={showParts}
                onChange={(event) => setShowParts(event.target.checked)}
              />
              分解线
            </label>
          ) : null}
          <label className="flex items-center pr-2 text-xs">
            <input
              type="checkbox"
              className="mr-1"
              checked={visible}
              onChange={(event) => setVisible(event.target.checked)}
            />
            显示
          </label>
        </BaseViewIcons>
      </div>
      {visible ? (
        <BaseViewBody className="h-full">
          <ThemeConsumer>
            {({ isDarkMode }) =>
              events.length === 0 ? (
                <div className="py-4 text-sm opacity-70">等待掉速事件…</div>
              ) : (
                <ThemedDutyGrid
                  isDarkMode={isDarkMode}
                  events={events}
                  showParts={showParts}
                />
              )
            }
          </ThemeConsumer>
        </BaseViewBody>
      ) : null}
    </BaseView>
  );
}

export default FlywheelDutyArea;
