import React from 'react';

import {
  CALIB_PITCH_COLOR,
  CALIB_RANGE_COLOR,
  CALIB_VTGT_COLOR,
  SIDE_LABEL,
} from '@/flywheel/constants';
import type { CalibrationShot } from '@/flywheel/calibration';
import { formatClockShort } from '@/flywheel/format';
import type { FlywheelSide } from '@/flywheel/types';

/**
 * 一个标定数字：标签 + 大号值 + 单位（竖排）。
 *
 * 单位单独占一行，不跟数值挤在同一行：`text-4xl` 的等宽数字本身就宽
 * （`1320` 约 86 px），再拼上 `tick/s` 会在窄卡片里溢出。
 * `color` 与曲线同色，便于对上号。
 */
function CalibrationStat({
  label,
  value,
  unit,
  color,
}: {
  label: string;
  value: string;
  unit: string;
  color: string;
}) {
  return (
    <div className="flex min-w-0 flex-1 flex-col items-center justify-center">
      <div className="text-sm opacity-60">{label}</div>
      <div
        className="font-mono text-4xl font-semibold leading-none"
        style={{ color }}
      >
        {value}
      </div>
      <div className="mt-0.5 text-sm opacity-70">{unit}</div>
    </div>
  );
}

function numberOrDash(value: number, digits: number): string {
  return Number.isFinite(value) ? value.toFixed(digits) : '—';
}

/**
 * 标定模式下卡片中间那块：三个被放大的标定数字（仰角 / 目标速度 / 测距）。
 *
 * 「标定哪一侧就看对侧那张卡」是用户定的映射：打小飞轮时数字出现在大飞轮卡，
 * 打大飞轮时出现在小飞轮卡；所以本卡与最新一发同侧时只给一句占位提示，
 * 免得两个卡同时显示同一发数字。
 */
export default function FlywheelCalibrationBody({
  side,
  shot,
}: {
  side: FlywheelSide;
  shot: CalibrationShot | null;
}) {
  if (shot === null) {
    return (
      <div className="flex h-full flex-col items-center justify-center gap-1 text-sm opacity-70">
        <div>标定模式 · 等待标定数据…</div>
        <div className="text-xs opacity-70">
          运行 AimModelCalibrationSimple 并打一发
        </div>
      </div>
    );
  }

  if (shot.side === side) {
    return (
      <div className="flex h-full flex-col items-center justify-center gap-1 px-4 text-center text-sm opacity-70">
        <div>最新一发来自本侧（{SIDE_LABEL[shot.side]}）</div>
        <div className="text-xs opacity-70">标定数据显示在对侧那张卡</div>
      </div>
    );
  }

  return (
    <div className="flex h-full flex-col">
      <div className="flex items-center justify-center gap-2 pb-1 text-sm opacity-60">
        <span>
          ball={shot.ball} · 来自{SIDE_LABEL[shot.side]}
        </span>
        <span className={shot.ready ? 'text-emerald-500' : 'text-amber-500'}>
          {shot.ready ? 'RDY' : '未就绪'}
        </span>
      </div>
      <div className="flex flex-1 items-stretch">
        <CalibrationStat
          label="pitch"
          value={numberOrDash(shot.pitchDeg, 1)}
          unit="deg"
          color={CALIB_PITCH_COLOR}
        />
        <CalibrationStat
          label="vTgt"
          value={numberOrDash(shot.targetSpeed, 0)}
          unit="tick/s"
          color={CALIB_VTGT_COLOR}
        />
        <CalibrationStat
          label="range"
          value={numberOrDash(shot.rangeIn, 1)}
          unit="in"
          color={CALIB_RANGE_COLOR}
        />
      </div>
      <div className="pt-1 text-center text-xs opacity-50">
        更新于 {formatClockShort(shot.changedAt)}
      </div>
    </div>
  );
}
