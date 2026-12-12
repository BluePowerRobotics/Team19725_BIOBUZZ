/**
 * 预算条 —— `30000 - Σ(robot 泳道名义时长)` 的余量可视化。
 *
 * 口径：只算 `lane === 'robot'` 的 `dur` 之和（`path` 泳道不占机器人执行时间，
 * 它的块是「喂给 robot 泳道的参数」，见 README §3.3(d)）。占用比例按
 * `AUTONOMOUS_DURATION_MS` 归一化，超时后条变红并显示「超出 Xms」。
 */

import type { ReactElement } from 'react';
import { AUTONOMOUS_DURATION_MS } from '../../model/ir';
import { fmtMs } from '../shared/format';
import './BudgetBar.css';

export interface BudgetBarProps {
  /** 机器人泳道名义时长之和（ms） */
  usedMs: number;
  /** 余量（ms）；负数即超时 */
  remainingMs: number;
  /** 机器人泳道节点数（提示用） */
  robotNodeCount: number;
}

export default function BudgetBar({ usedMs, remainingMs, robotNodeCount }: BudgetBarProps): ReactElement {
  const over = remainingMs < 0;
  const ratio = Math.min(1, Math.max(0, usedMs / AUTONOMOUS_DURATION_MS));
  /** 余量占 2 秒以内时变黄，提醒「没有收尾空间」 */
  const tight = !over && remainingMs < 2000;

  return (
    <div className={`tl-budget${over ? ' is-over' : tight ? ' is-tight' : ''}`}>
      <div className="tl-budget-head">
        <span className="tl-budget-label">预算</span>
        <span className="tl-budget-nums mono">
          {fmtMs(usedMs)} / {fmtMs(AUTONOMOUS_DURATION_MS)}
        </span>
        <span className="tl-budget-rest mono">
          {over ? `超出 ${fmtMs(-remainingMs)}` : `余 ${fmtMs(remainingMs)}`}
        </span>
        <span className="tl-budget-count faint mono">{robotNodeCount} 个机器人节点</span>
      </div>

      <div
        className="tl-budget-track"
        role="progressbar"
        aria-valuemin={0}
        aria-valuemax={AUTONOMOUS_DURATION_MS}
        aria-valuenow={Math.round(usedMs)}
        aria-label="名义时长占用"
      >
        <div className="tl-budget-fill" style={{ width: `${ratio * 100}%` }} />
        {/* 停车兜底阈值：少于 PARK_TIME_THRESHOLD_MS 时机器人在最后要留出停车时间 */}
        <div className="tl-budget-mark" style={{ left: '90%' }} title="剩 3s：停车兜底阈值" />
      </div>
    </div>
  );
}
