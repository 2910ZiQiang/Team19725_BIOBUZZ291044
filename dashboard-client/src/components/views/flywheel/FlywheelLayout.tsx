import React from 'react';

import Tile from '@/components/Layout/Tile';
import TileGrid from '@/components/Layout/TileGrid';
import LoggingView from '@/components/views/LoggingView/LoggingView';
import OpModeView from '@/components/views/OpModeView';

import { useFlywheelIngest } from '@/flywheel/useFlywheelIngest';

import FlywheelDutyArea from './FlywheelDutyArea';
import FlywheelEventArea from './FlywheelEventArea';
import FlywheelFullView from './FlywheelFullView';
import FlywheelVelocityView from './FlywheelVelocityView';

/**
 * Layout of the "Flywheel" preset (see the annotated screenshot in
 * BIOBUZZ_FLYWHEEL_MODE.md):
 *
 *   row 1  Op mode                         | Logging
 *   row 2  小飞轮 目标/当前 (1 s window)   | 大飞轮 目标/当前 (1 s window)
 *   row 3  小飞轮 全时间 目标/当前        | 大飞轮 全时间 目标/当前
 *   row 4  自动检测到的起速 / 掉速事件图（整行，可滚动）
 *   row 5  掉速期 duty 放大图（整行，可关闭）
 *
 * `useFlywheelIngest` is the single telemetry -> engine ingest point of the
 * preset; it also clears the history when the next opmode run starts.
 */
function FlywheelLayout() {
  useFlywheelIngest();

  return (
    <TileGrid gridTemplate="240px 300px 300px minmax(360px, 1fr) minmax(300px, 0.8fr) / 50% 50%">
      <Tile row={1} col={1}>
        <OpModeView />
      </Tile>
      <Tile row={1} col={2}>
        <LoggingView />
      </Tile>

      <Tile row={2} col={1}>
        <FlywheelVelocityView side="small" />
      </Tile>
      <Tile row={2} col={2}>
        <FlywheelVelocityView side="big" />
      </Tile>

      <Tile row={3} col={1}>
        <FlywheelFullView side="small" />
      </Tile>
      <Tile row={3} col={2}>
        <FlywheelFullView side="big" />
      </Tile>

      <Tile row={4} col="1 / span 2">
        <FlywheelEventArea />
      </Tile>

      <Tile row={5} col="1 / span 2">
        <FlywheelDutyArea />
      </Tile>
    </TileGrid>
  );
}

export default FlywheelLayout;
