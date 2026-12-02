import { useEffect, useRef } from 'react';
import { useSelector } from 'react-redux';

import OpModeStatus from '@/enums/OpModeStatus';
import { RootState } from '@/store/reducers';

import { flywheelEngine } from './engine';

/**
 * Single ingest point of the flywheel preset. Every telemetry batch is fed into
 * the engine once (no matter how many flywheel views are mounted) and the whole
 * history is cleared when a new opmode run starts.
 */
export function useFlywheelIngest(): void {
  const telemetry = useSelector((state: RootState) => state.telemetry);
  const activeOpMode = useSelector((state: RootState) => state.status.activeOpMode);
  const opModeStatus = useSelector((state: RootState) => state.status.activeOpModeStatus);
  const previousRef = useRef<{ name: string; status: string } | null>(null);

  useEffect(() => {
    flywheelEngine.ingest(telemetry);
  }, [telemetry]);

  useEffect(() => {
    if (activeOpMode === '') {
      // robot unavailable or no opmode selected: keep whatever was collected
      return;
    }
    const previous = previousRef.current;
    previousRef.current = { name: activeOpMode, status: opModeStatus };
    if (previous === null) {
      flywheelEngine.reset();
      return;
    }
    const anotherOpMode = previous.name !== activeOpMode;
    const startedAgain = previous.status === OpModeStatus.STOPPED && opModeStatus !== OpModeStatus.STOPPED;
    if (anotherOpMode || startedAgain) {
      // 用户要求：下一次启动清空上一轮的数据与事件图
      flywheelEngine.reset();
    }
  }, [activeOpMode, opModeStatus]);
}
