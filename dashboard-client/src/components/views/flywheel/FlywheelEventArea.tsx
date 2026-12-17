import React, { useMemo } from 'react';

import BaseView, {
  BaseViewBody,
  BaseViewHeading,
  BaseViewIcons,
} from '@/components/views/BaseView';
import type { ChartStyle } from '@/flywheel/chart';
import { MAX_EVENT_CARDS, SIDE_LABEL, SIDE_ORDER } from '@/flywheel/constants';
import { flywheelEngine } from '@/flywheel/engine';
import { describeEvent } from '@/flywheel/eventChart';
import { EVENT_KIND_LABEL, formatClock } from '@/flywheel/format';
import { describeKeys } from '@/flywheel/keys';
import type { FlywheelEvent } from '@/flywheel/types';
import { useEngineTick } from '@/flywheel/useEngineTick';
import { useSessionState } from '@/flywheel/useSession';
import {
  FLYWHEEL_VERSION_LABEL,
  FLYWHEEL_VERSION_TITLE,
} from '@/flywheel/version';
import { colors, ThemeConsumer } from '@/hooks/useTheme';

import FlywheelEventTile from './FlywheelEventTile';

type EventGridProps = {
  events: FlywheelEvent[];
  older: FlywheelEvent[];
  hints: string;
  style: ChartStyle;
};

function EventGrid({ events, older, hints, style }: EventGridProps) {
  return (
    <div>
      <div className="pb-1 pt-1 text-xs opacity-70">数据源：{hints}</div>
      {events.length === 0 ? (
        <div className="py-4 text-sm opacity-70">等待起速或掉速事件…</div>
      ) : (
        <div className="grid grid-cols-1 gap-2 md:grid-cols-2 xl:grid-cols-3">
          {events.map((event) => (
            <FlywheelEventTile
              key={event.id}
              event={event}
              style={style}
              relativeT={event.tStart - flywheelEngine.firstActiveT(event.side)}
            />
          ))}
        </div>
      )}
      {older.length > 0 ? (
        <details className="mt-3 text-xs">
          <summary className="cursor-pointer opacity-80">
            更早的 {older.length} 次事件（只保留时间与指标，图像可由 Logging CSV
            反算）
          </summary>
          <ul className="mt-1 space-y-0.5">
            {older.map((event) => (
              <li key={event.id} className="opacity-80">
                {formatClock(event.tStart)} · {SIDE_LABEL[event.side]} ·{' '}
                {EVENT_KIND_LABEL[event.kind]} · {describeEvent(event)[0]}
              </li>
            ))}
          </ul>
        </details>
      ) : null}
    </div>
  );
}

type ThemedEventGridProps = Omit<EventGridProps, 'style'> & {
  isDarkMode: boolean;
};

function ThemedEventGrid({
  isDarkMode,
  ...gridProps
}: ThemedEventGridProps) {
  const style = useMemo<ChartStyle>(
    () => ({
      gridColor: isDarkMode ? colors.slate[500] : colors.gray[300],
      textColor: isDarkMode ? colors.slate[100] : colors.gray[900],
      fontSize: 11,
      padding: 8,
      maxTicks: 5,
    }),
    [isDarkMode],
  );
  return <EventGrid {...gridProps} style={style} />;
}

/**
 * Bottom tile of the Flywheel preset: every detected spin-up / drop becomes one
 * frozen zoom card (newest first, at most 15 charts). Older events keep their
 * time and metrics only, which is enough to re-plot them from the Logging CSV.
 */
function FlywheelEventArea() {
  useEngineTick(250);
  const session = useSessionState();

  const complete = flywheelEngine.events.filter(
    (event) => event.complete && event.samples.length > 1,
  );
  const events = complete.slice(-MAX_EVENT_CARDS).reverse();
  const older = complete
    .slice(0, Math.max(0, complete.length - MAX_EVENT_CARDS))
    .reverse();
  const hints = SIDE_ORDER.map(
    (side) => `${SIDE_LABEL[side]} ${describeKeys(flywheelEngine.keyHints[side])}`,
  ).join('｜');

  return (
    <BaseView className="flex flex-col overflow-auto">
      <div className="flex">
        <BaseViewHeading>飞轮事件（自动检测：起速 / 掉速）</BaseViewHeading>
        <BaseViewIcons>
          <span className="pr-2 text-sm">
            已检测 {complete.length} 次 · {session.label}
          </span>
          <span
            className="pr-2 text-xs opacity-60"
            title={FLYWHEEL_VERSION_TITLE}
          >
            {FLYWHEEL_VERSION_LABEL}
          </span>
          <button
            type="button"
            className="rounded border border-gray-300 px-2 py-0.5 text-xs dark:border-slate-600"
            onClick={() => flywheelEngine.reset()}
          >
            清空
          </button>
        </BaseViewIcons>
      </div>
      <BaseViewBody className="h-full">
        <ThemeConsumer>
          {({ isDarkMode }) => (
            <ThemedEventGrid
              isDarkMode={isDarkMode}
              events={events}
              older={older}
              hints={hints}
            />
          )}
        </ThemeConsumer>
      </BaseViewBody>
    </BaseView>
  );
}

export default FlywheelEventArea;
