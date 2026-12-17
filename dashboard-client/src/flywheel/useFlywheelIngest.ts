import { useEffect, useRef } from 'react';
import { useSelector } from 'react-redux';

import OpModeStatus from '@/enums/OpModeStatus';
import { RootState } from '@/store/reducers';

import { ingestCalibration, resetCalibration } from './calibration';
import { flywheelEngine } from './engine';

/**
 * Single ingest point of the flywheel preset. Every telemetry batch is fed into
 * the engine once (no matter how many flywheel views are mounted).
 *
 * History survives an opmode stop on purpose (the graphs stay readable after the
 * run), so the engine is only cleared when a run really starts again: the opmode
 * status has to become RUNNING while the previous state was not RUNNING. Merely
 * selecting another opmode in the driver station, entering INIT or stopping does
 * not clear anything.
 *
 * The calibration digest (the `--- Last shot ---` block a tuning opmode writes
 * into the log) is parsed here too, so both consumers share this one batch.
 */
export function useFlywheelIngest(): void {
  const telemetry = useSelector((state: RootState) => state.telemetry);
  const activeOpMode = useSelector((state: RootState) => state.status.activeOpMode);
  const opModeStatus = useSelector((state: RootState) => state.status.activeOpModeStatus);
  const runningRef = useRef(false);

  useEffect(() => {
    flywheelEngine.ingest(telemetry);
    // 标定程序把最后一发摘要写进 log，与飞轮数值同源同一批，顺带解析
    ingestCalibration(telemetry);
  }, [telemetry]);

  useEffect(() => {
    const running = opModeStatus === OpModeStatus.RUNNING && activeOpMode !== '';
    if (running && !runningRef.current) {
      // 用户要求：下一次真正启动时才清空上一轮的数据与事件图
      flywheelEngine.reset();
      resetCalibration();
    }
    runningRef.current = running;
  }, [activeOpMode, opModeStatus]);
}
