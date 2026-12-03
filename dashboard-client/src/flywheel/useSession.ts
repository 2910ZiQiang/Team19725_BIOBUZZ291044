import { useSelector } from 'react-redux';

import OpModeStatus from '@/enums/OpModeStatus';
import { RootState } from '@/store/reducers';

import { flywheelEngine } from './engine';
import { formatClockShort } from './format';
import { useEngineTick } from './useEngineTick';

export type SessionState = {
  /** an opmode is running right now */
  running: boolean;
  /** the telemetry stream stopped (opmode stopped, robot unplugged, ...) */
  stalled: boolean;
  /** wall clock of the newest telemetry packet (NaN before the first one) */
  lastIngest: number;
  /** short status line shown in the tile headings */
  label: string;
};

/**
 * Session state of the flywheel preset. The history is kept after a run ends, so
 * the tiles need to say whether what they show is live or frozen -- and that the
 * frozen data stays until the next run starts.
 */
export function useSessionState(): SessionState {
  // re-evaluates the stall timeout even when no telemetry arrives any more
  useEngineTick(500);

  const activeOpMode = useSelector((state: RootState) => state.status.activeOpMode);
  const opModeStatus = useSelector((state: RootState) => state.status.activeOpModeStatus);

  const running = activeOpMode !== '' && opModeStatus === OpModeStatus.RUNNING;
  const stalled = flywheelEngine.isStalled();
  const lastIngest = flywheelEngine.lastIngestTime();
  const hasData = Number.isFinite(lastIngest);

  let label: string;
  if (!hasData) {
    label = '等待飞轮遥测…';
  } else if (running && !stalled) {
    label = '运行中';
  } else if (running) {
    label = '遥测中断 · 已保留';
  } else {
    label = `已停止 ${formatClockShort(lastIngest)} · 保留至下次启动`;
  }

  return { running, stalled, lastIngest, label };
}
