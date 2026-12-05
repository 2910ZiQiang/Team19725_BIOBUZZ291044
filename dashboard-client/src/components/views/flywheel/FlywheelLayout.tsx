import React from 'react';

import Tile from '@/components/Layout/Tile';
import TileGrid from '@/components/Layout/TileGrid';
import ConfigView from '@/components/views/ConfigView/ConfigView';
import LoggingView from '@/components/views/LoggingView/LoggingView';
import OpModeView from '@/components/views/OpModeView';
import TelemetryView from '@/components/views/TelemetryView';

import { useFlywheelIngest } from '@/flywheel/useFlywheelIngest';

import FlywheelDutyArea from './FlywheelDutyArea';
import FlywheelEventArea from './FlywheelEventArea';
import FlywheelFullView from './FlywheelFullView';
import FlywheelVelocityView from './FlywheelVelocityView';

/**
 * Layout of the "Flywheel" preset (see the annotated screenshot in
 * BIOBUZZ_FLYWHEEL_MODE.md):
 *
 *   row 1  Op mode | Telemetry            | Configuration (spans rows 1-2)
 *   row 2  小飞轮 1 s window | 大飞轮 1 s window |   (columns 1-2 only)
 *   row 3  起速 / 掉速事件表（整行，固定两行卡高，区内滚动）
 *   row 4  掉速期 duty 及分解表（整行，固定两行卡高，区内滚动）
 *   row 5  总时间 小飞轮 (Logging 左侧，跨 rows 5-6) | 总时间 大飞轮
 *   row 6  总时间 小飞轮 (left, see row 5)          | 总时间 大飞轮
 *
 * Columns are `2fr 2fr 1.6fr`: the config panel keeps a third of the width on
 * the first two rows, the event and duty tables use the full width below.
 *
 * `useFlywheelIngest` is the single telemetry -> engine ingest point of the
 * preset; it also clears the history when the next opmode run starts.
 */
function FlywheelLayout() {
  useFlywheelIngest();

  return (
    <TileGrid gridTemplate="240px 300px 520px 560px minmax(260px, 1fr) minmax(260px, 1fr) / minmax(0, 2fr) minmax(0, 2fr) minmax(0, 1.6fr)">
      <Tile row={1} col={1}>
        <OpModeView />
      </Tile>
      <Tile row={1} col={2}>
        <TelemetryView />
      </Tile>
      <Tile row="1 / span 2" col={3}>
        <ConfigView />
      </Tile>

      <Tile row={2} col={1}>
        <FlywheelVelocityView side="small" />
      </Tile>
      <Tile row={2} col={2}>
        <FlywheelVelocityView side="big" />
      </Tile>

      <Tile row={3} col="1 / span 3">
        <FlywheelEventArea />
      </Tile>

      <Tile row={4} col="1 / span 3">
        <FlywheelDutyArea />
      </Tile>

      <Tile row="5 / span 2" col={1}>
        <LoggingView />
      </Tile>
      <Tile row={5} col="2 / span 2">
        <FlywheelFullView side="small" />
      </Tile>
      <Tile row={6} col="2 / span 2">
        <FlywheelFullView side="big" />
      </Tile>
    </TileGrid>
  );
}

export default FlywheelLayout;
