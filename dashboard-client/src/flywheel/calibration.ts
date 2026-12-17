import { useCallback, useEffect, useState } from 'react';

import type { Telemetry } from '@/store/types/telemetry';

import type { FlywheelSide } from './types';

/**
 * 标定特化数据。
 *
 * `AimModelCalibrationSimple` 每帧都会把「上一发」摘要打进 telemetry 的 log：
 *
 *   --- Last shot ---
 *   ball=SMALL pos=0.100 pitch=62.8deg cot=0.514 vTgt=1320 vAct=1320
 *   range=39.5in vTgt2=1742400 vAct2=1742400 range2=1560.1 err=-24.1 RDY 12.8V
 *
 * 还没打过球时第二行是 `(no shot recorded yet)`。非 Simple 版
 * （`AimModelCalibration`）在同一行前面多一个 `Big#3 t=1.2s ` 前缀，所以这里按
 * token 抓取、不锚定行首。`vTgt2=` / `range2=` 是平方项，正则里 `=` 紧跟数值，
 * 因此 `vTgt2=…` 不会被误当成 `vTgt=`。
 */
export type CalibrationShot = {
  /** 这一发打的是哪一侧飞轮（ball=BIG / SMALL） */
  side: FlywheelSide;
  /** 原始 token，'BIG' / 'SMALL' */
  ball: string;
  /** 舵机目标仰角（物理角度，度）；模型未标定时机器人会打 NaN，这里给 NaN */
  pitchDeg: number;
  /** 该发使用的目标速度（tick/s），对应 log 的 vTgt= */
  targetSpeed: number;
  /** 该发的测距（in），对应 log 的 range= */
  rangeIn: number;
  /** 机器人自报这一发是否就绪（RDY / -） */
  ready: boolean;
  /** 这条内容第一次出现时的浏览器时钟（ms），用于显示「更新于」 */
  changedAt: number;
};

const BALL_RE = /ball=([A-Za-z]+)/;
const PITCH_RE = /(?:^|\s)pitch=(-?\d+(?:\.\d+)?)deg/;
const VTGT_RE = /(?:^|\s)vTgt=(-?\d+(?:\.\d+)?)/;
const RANGE_RE = /(?:^|\s)range=(-?\d+(?:\.\d+)?)in/;
/** 行尾的 `RDY 12.8V` / `- 12.8V` */
const READY_RE = /(?:^|\s)RDY(?:\s|$)/;

function toNumber(raw: string | undefined): number {
  if (raw === undefined) {
    return Number.NaN;
  }
  const value = Number.parseFloat(raw);
  return Number.isFinite(value) ? value : Number.NaN;
}

/**
 * 解析一行「上一发」摘要。返回 null 表示这不是一发有效的标定记录
 * （没有 ball= 或球别不认识），调用方应忽略该行。
 */
export function parseShotLine(line: string): CalibrationShot | null {
  const ballMatch = BALL_RE.exec(line);
  if (ballMatch === null) {
    return null;
  }
  const ball = ballMatch[1].toUpperCase();
  let side: FlywheelSide;
  if (ball === 'BIG') {
    side = 'big';
  } else if (ball === 'SMALL') {
    side = 'small';
  } else {
    return null;
  }
  const pitch = PITCH_RE.exec(line);
  const vtgt = VTGT_RE.exec(line);
  const range = RANGE_RE.exec(line);
  return {
    side,
    ball,
    pitchDeg: toNumber(pitch?.[1]),
    targetSpeed: toNumber(vtgt?.[1]),
    rangeIn: toNumber(range?.[1]),
    ready: READY_RE.test(line),
    changedAt: 0,
  };
}

/** 判断两条记录是不是「同一发」——内容不变就不刷新时间戳。 */
function sameShot(a: CalibrationShot, b: CalibrationShot): boolean {
  return (
    a.side === b.side &&
    Object.is(a.pitchDeg, b.pitchDeg) &&
    Object.is(a.targetSpeed, b.targetSpeed) &&
    Object.is(a.rangeIn, b.rangeIn) &&
    a.ready === b.ready
  );
}

/**
 * 只保存「当前这一发」：机器人每帧都会重发同一行，所以不能每帧都当新数据，
 * 否则「更新于」会一直变成当前时刻。内容真的变了才算新的一发。
 */
let shot: CalibrationShot | null = null;
const listeners = new Set<() => void>();

function notify(): void {
  for (const listener of listeners) {
    listener();
  }
}

/**
 * 从一批遥测包里抽最新的「上一发」摘要。与 `flywheelEngine.ingest` 并列，
 * 由 `useFlywheelIngest` 调用：标定走 log 通道，飞轮曲线走 data 通道。
 */
export function ingestCalibration(batch: Telemetry): void {
  if (batch.length === 0) {
    return;
  }
  let found: CalibrationShot | null = null;
  for (const packet of batch) {
    const lines = packet.log;
    if (lines === undefined || lines.length === 0) {
      continue;
    }
    for (const line of lines) {
      if (typeof line !== 'string' || line.indexOf('ball=') < 0) {
        continue;
      }
      const parsed = parseShotLine(line);
      if (parsed !== null) {
        // 同一批里越靠后的包越新
        found = parsed;
      }
    }
  }
  if (found === null) {
    return;
  }
  if (shot !== null && sameShot(shot, found)) {
    return;
  }
  shot = { ...found, changedAt: Date.now() };
  notify();
}

/** 当前这一发标定记录（没有时为 null）。 */
export function currentShot(): CalibrationShot | null {
  return shot;
}

/** 新一轮启动/切换 opmode 时清空（历史不跨 run 保留）。 */
export function resetCalibration(): void {
  if (shot === null) {
    return;
  }
  shot = null;
  notify();
}

/** 订阅「当前这一发」的变化。 */
export function subscribeCalibration(listener: () => void): () => void {
  listeners.add(listener);
  return () => {
    listeners.delete(listener);
  };
}

/** 组件用：当前这一发标定记录，内容变化时重渲染。 */
export function useCalibrationShot(): CalibrationShot | null {
  const [value, setValue] = useState<CalibrationShot | null>(shot);

  useEffect(() => {
    const listener = () => setValue(shot);
    listeners.add(listener);
    listener();
    return () => {
      listeners.delete(listener);
    };
  }, []);

  return value;
}

/**
 * 标定模式开关（每张卡各一个，互不影响）。
 * 不落 localStorage：刷新页面即回到正常的飞轮曲线模式。
 */
export function useCalibrationMode(): [boolean, (next: boolean) => void] {
  const [enabled, setEnabled] = useState(false);
  const toggle = useCallback((next: boolean) => setEnabled(next), []);
  return [enabled, toggle];
}
