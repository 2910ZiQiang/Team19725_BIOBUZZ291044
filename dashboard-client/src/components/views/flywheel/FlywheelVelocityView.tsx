import React from 'react';
import { useSelector } from 'react-redux';

import BaseView, {
  BaseViewBody,
  BaseViewHeading,
  BaseViewHeadingProps,
  BaseViewIcons,
  BaseViewProps,
} from '@/components/views/BaseView';
import GraphCanvas from '@/components/views/GraphView/GraphCanvas';
import {
  CURRENT_COLOR,
  SIDE_LABEL,
  TARGET_COLOR,
} from '@/flywheel/constants';
import { formatVelocity } from '@/flywheel/format';
import { resolveKeys } from '@/flywheel/keys';
import type { FlywheelSide } from '@/flywheel/types';
import { colors, ThemeConsumer } from '@/hooks/useTheme';
import { RootState } from '@/store/reducers';

/** fixed window of the two live graphs (ms) */
export const FLYWHEEL_WINDOW_MS = 1000;

const TARGET_SERIES = '目标';
const CURRENT_SERIES = '当前';

type FlywheelVelocityViewProps = BaseViewProps &
  BaseViewHeadingProps & {
    side: FlywheelSide;
  };

function sampleValue(data: { [key: string]: string }, key?: string): number {
  if (key === undefined) return 0;
  const raw = data[key];
  if (raw === undefined) return 0;
  const value = parseFloat(raw);
  return Number.isFinite(value) ? value : 0;
}

/**
 * Live 1 s window of one flywheel: target and current velocity in one graph.
 *
 * Every telemetry packet draws one sample for both series (20 ms data stays at
 * 20 ms), and a missing key is drawn as 0 instead of being skipped -- the same
 * contract as the Test preset. The captions are resolved per packet, so the
 * graph also works with the flat keys of a single motor bench opmode.
 */
function FlywheelVelocityView({
  side,
  isDraggable,
  isUnlocked,
}: FlywheelVelocityViewProps) {
  const telemetry = useSelector((state: RootState) => state.telemetry);

  const graphData = telemetry.map((packet) => {
    const keys = resolveKeys(packet.data, side);
    return [
      {
        name: 'time',
        value: packet.timestamp,
      },
      {
        name: TARGET_SERIES,
        value: sampleValue(packet.data, keys.target),
      },
      {
        name: CURRENT_SERIES,
        value: sampleValue(packet.data, keys.current),
      },
    ];
  });

  const last = telemetry.length === 0 ? undefined : telemetry[telemetry.length - 1];
  const lastKeys = last === undefined ? undefined : resolveKeys(last.data, side);
  const targetValue = last === undefined ? Number.NaN : sampleValue(last.data, lastKeys?.target);
  const currentValue = last === undefined ? Number.NaN : sampleValue(last.data, lastKeys?.current);

  return (
    <BaseView className="flex flex-col overflow-auto" isUnlocked={isUnlocked}>
      <div className="flex">
        <BaseViewHeading isDraggable={isDraggable}>
          {SIDE_LABEL[side]} 目标/当前（1s 窗口）
        </BaseViewHeading>
        <BaseViewIcons>
          <span className="pr-1 text-sm">
            目标 {formatVelocity(targetValue)} · 当前 {formatVelocity(currentValue)}
          </span>
        </BaseViewIcons>
      </div>
      <BaseViewBody className="h-full">
        <ThemeConsumer>
          {({ isDarkMode }) => (
            <GraphCanvas
              data={graphData}
              options={{
                windowMs: FLYWHEEL_WINDOW_MS,
                colors: [TARGET_COLOR, CURRENT_COLOR],
                gridLineColor: isDarkMode
                  ? colors.slate[500]
                  : colors.gray[300],
                textColor: isDarkMode ? colors.slate[100] : colors.gray[900],
              }}
              paused={false}
              pausedTime={0}
            />
          )}
        </ThemeConsumer>
      </BaseViewBody>
    </BaseView>
  );
}

export default FlywheelVelocityView;
