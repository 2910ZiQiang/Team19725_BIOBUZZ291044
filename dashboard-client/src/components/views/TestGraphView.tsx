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
import { RootState } from '@/store/reducers';
import { colors, ThemeConsumer } from '@/hooks/useTheme';

/**
 * The graphs shown by the "Test" dashboard preset.
 *
 * Unlike the regular Graph view, this view has a hard-coded variable and a
 * fixed window, and it never asks the user to pick keys:
 *
 *  - every telemetry packet draws one sample for the variable (so 20 FPS
 *    telemetry produces 20 samples per second);
 *  - if a packet does not carry the variable (or carries a non-numeric value)
 *    the sample is drawn as 0 instead of being skipped.
 *
 * That zero-fill behaviour makes the line drop to zero on any frame that did
 * not report the variable, which is exactly the contract the Test preset is
 * meant to demonstrate (the `o` graph uses this: the op mode never sends `o`).
 */
export const TEST_GRAPH_KEY = 'x';
export const TEST_GRAPH_WINDOW_MS = 1000;

type TestGraphViewProps = BaseViewProps &
  BaseViewHeadingProps & {
    /** Telemetry key drawn by this view. */
    variableKey?: string;
    /** Fixed graph window in milliseconds. */
    windowMs?: number;
  };

function sampleValue(
  data: { [key: string]: string },
  variableKey: string,
): number {
  const raw = data[variableKey];
  if (raw === undefined) return 0;

  const value = parseFloat(raw);
  return Number.isFinite(value) ? value : 0;
}

function TestGraphView({
  isDraggable,
  isUnlocked,
  variableKey = TEST_GRAPH_KEY,
  windowMs = TEST_GRAPH_WINDOW_MS,
}: TestGraphViewProps) {
  const telemetry = useSelector((state: RootState) => state.telemetry);

  const graphData = telemetry.map((packet) => [
    {
      name: 'time',
      value: packet.timestamp,
    },
    {
      name: variableKey,
      value: sampleValue(packet.data, variableKey),
    },
  ]);

  const latestValue =
    telemetry.length === 0
      ? Number.NaN
      : sampleValue(telemetry[telemetry.length - 1].data, variableKey);

  return (
    <BaseView className="flex flex-col overflow-auto" isUnlocked={isUnlocked}>
      <div className="flex">
        <BaseViewHeading isDraggable={isDraggable}>
          {variableKey} (window {windowMs} ms)
        </BaseViewHeading>
        <BaseViewIcons>
          <span className="pr-1 text-sm">
            {Number.isFinite(latestValue)
              ? `${variableKey} = ${latestValue.toFixed(2)}`
              : `waiting for ${variableKey}`}
          </span>
        </BaseViewIcons>
      </div>
      <BaseViewBody className="h-full">
        <ThemeConsumer>
          {({ isDarkMode }) => (
            <GraphCanvas
              data={graphData}
              options={{
                windowMs,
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

export default TestGraphView;
