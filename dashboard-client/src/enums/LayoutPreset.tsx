import { Values } from '@/typeHelpers';

import TileGrid from '@/components/Layout/TileGrid';
import Tile from '@/components/Layout/Tile';
import ConfigurableLayout from '@/components/ConfigurableLayout/ConfigurableLayout';

import OpModeView from '@/components/views/OpModeView';
import CameraView from '@/components/views/CameraView';
import GraphView from '@/components/views/GraphView/GraphView';
import ConfigView from '@/components/views/ConfigView/ConfigView';
import TelemetryView from '@/components/views/TelemetryView';
import FieldView from '@/components/views/FieldView/FieldView';
import LoggingView from '@/components/views/LoggingView/LoggingView';
import RecorderView from '@/components/views/RecorderView/RecorderView';
import HardwareView from '@/components/views/HardwareView';
import HardwareConfigView from '@/components/views/HardwareConfigView';
import TestGraphView from '@/components/views/TestGraphView';
import FlywheelLayout from '@/components/views/flywheel/FlywheelLayout';

const LayoutPreset = {
  DEFAULT: 'DEFAULT',
  FIELD: 'FIELD',
  GRAPH: 'GRAPH',
  ORIGINAL: 'ORIGINAL',
  TEST: 'TEST',
  FLYWHEEL: 'FLYWHEEL',
  CONFIGURABLE: 'CONFIGURABLE',
} as const;

type Layout = {
  name: string;
  content: JSX.Element;
};

const LAYOUT_DETAILS: { [key in Values<typeof LayoutPreset>]: Layout } = {
  [LayoutPreset.DEFAULT]: {
    name: 'Default',
    content: (
      <TileGrid gridTemplate="220px calc(60% - 220px) 40% / 30% 40% 30%">
        <Tile row="1 / span 1" col={1}>
          <OpModeView />
        </Tile>
        <Tile row="2 / span 2" col={1}>
          <CameraView />
        </Tile>
        <Tile row="1 / span 3" col={2}>
          <GraphView />
        </Tile>
        <Tile row="1 / span 2" col={3}>
          <ConfigView />
        </Tile>
        <Tile row={3} col={3}>
          <TelemetryView />
        </Tile>
      </TileGrid>
    ),
  },
  [LayoutPreset.FIELD]: {
    name: 'Field',
    content: (
      <TileGrid gridTemplate="220px calc(60% - 220px) 40% / 30% 40% 30%">
        <Tile row="1 / span 1" col={1}>
          <OpModeView />
        </Tile>
        <Tile row="2 / span 2" col={1}>
          <FieldView />
        </Tile>
        <Tile row="1 / span 3" col={2}>
          <GraphView />
        </Tile>
        <Tile row="1 / span 2" col={3}>
          <ConfigView />
        </Tile>
        <Tile row={3} col={3}>
          <TelemetryView />
        </Tile>
      </TileGrid>
    ),
  },
  [LayoutPreset.GRAPH]: {
    name: 'Graph',
    content: (
      <TileGrid gridTemplate="100% / 50% 50%">
        <Tile row={1} col={1}>
          <GraphView />
        </Tile>
        <Tile row={1} col={2}>
          <GraphView />
        </Tile>
      </TileGrid>
    ),
  },
  [LayoutPreset.ORIGINAL]: {
    name: 'Original',
    content: (
      <TileGrid gridTemplate="60% 40% / 65% 35%">
        <Tile row="1 / span 2" col={1}>
          <GraphView />
        </Tile>
        <Tile row={1} col={2}>
          <ConfigView />
        </Tile>
        <Tile row={2} col={2}>
          <TelemetryView />
        </Tile>
      </TileGrid>
    ),
  },
  [LayoutPreset.TEST]: {
    name: 'Test',
    content: (
      // 4 graph rows (260 px) + 5 rows of regular views (320 px); the whole
      // page scrolls inside TileGrid.
      <TileGrid gridTemplate="260px 260px 260px 260px 320px 320px 320px 320px 320px / 50% 50%">
        {/* fixed-window graphs: x/y/z/a/b/c are sent by the test op mode, o is
            never sent so its line stays at 0 (zero-fill demo) */}
        <Tile row={1} col={1}>
          <TestGraphView variableKey="x" />
        </Tile>
        <Tile row={1} col={2}>
          <TestGraphView variableKey="y" />
        </Tile>
        <Tile row={2} col={1}>
          <TestGraphView variableKey="z" />
        </Tile>
        <Tile row={2} col={2}>
          <TestGraphView variableKey="a" />
        </Tile>
        <Tile row={3} col={1}>
          <TestGraphView variableKey="b" />
        </Tile>
        <Tile row={3} col={2}>
          <TestGraphView variableKey="c" />
        </Tile>
        <Tile row={4} col="1 / span 2">
          <TestGraphView variableKey="o" />
        </Tile>

        {/* all view types from the view picker */}
        <Tile row={5} col={1}>
          <OpModeView />
        </Tile>
        <Tile row={5} col={2}>
          <FieldView />
        </Tile>
        <Tile row={6} col={1}>
          <GraphView />
        </Tile>
        <Tile row={6} col={2}>
          <ConfigView />
        </Tile>
        <Tile row={7} col={1}>
          <TelemetryView />
        </Tile>
        <Tile row={7} col={2}>
          <LoggingView />
        </Tile>
        <Tile row={8} col={1}>
          <CameraView />
        </Tile>
        <Tile row={8} col={2}>
          <HardwareView />
        </Tile>
        <Tile row={9} col={1}>
          <RecorderView />
        </Tile>
        <Tile row={9} col={2}>
          <HardwareConfigView />
        </Tile>
      </TileGrid>
    ),
  },
  [LayoutPreset.FLYWHEEL]: {
    name: 'Flywheel',
    // 飞轮专用预设：Logging/OpMode + 两轮 1s 目标/当前 + 两轮全时间总图 + 事件图
    content: <FlywheelLayout />,
  },
  [LayoutPreset.CONFIGURABLE]: {
    name: 'Custom',
    content: <ConfigurableLayout />,
  },
};

export default Object.freeze({
  ...LayoutPreset,

  getName: (preset: Values<typeof LayoutPreset>) => LAYOUT_DETAILS[preset].name,

  getContent: (preset: Values<typeof LayoutPreset>) =>
    LAYOUT_DETAILS[preset]?.content ??
    LAYOUT_DETAILS[LayoutPreset.DEFAULT].content,
});

export type LayoutPresetType = Values<typeof LayoutPreset>;
