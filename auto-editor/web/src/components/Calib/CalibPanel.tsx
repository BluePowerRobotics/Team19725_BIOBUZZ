/**
 * 位姿标定器界面（README §3.5）。
 *
 * ⚠ **FTC 是纯里程计，没有外部真值；本标定器录的是相对轨迹。**
 * 手动推机器人短距离慢推基本准确，快推或打滑会漂，而且**无法知道漂了多少**。
 * 所以这里不做「校准绝对位姿」，只做「录相对轨迹」：从基准点开始记录相对位移，
 * 真值只能靠场地几何反证（推到已知边线检查读数是否在 ±72in 附近）。
 * 「打锚点」（用视觉测量值覆盖里程计值）需要视觉锚定，**暂未实现**（见下方按钮的说明）。
 *
 * 界面组成：
 * - 大按钮「开始采样 / 停止采样」+ `recording` 状态 + 已采样点数 + 已用时；
 * - 实时位姿大数字（x / y 英寸、heading 度）；
 * - 采样点列表（最后 50 条 + 总数）；
 * - 「导出轨迹」→ 发 `calib.export`，收 `calib.result.poses` → 转 `poseList` →
 *   「插入到当前程序」生成一个 `motion.followPoses` 节点；
 * - 小场地视图（复用 `FieldView`）。
 */

import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type { ReactElement } from 'react';
import type { AutoProgram, ProgramNode } from '../../model/ir';
import { AUTONOMOUS_DURATION_MS, newNode } from '../../model/ir';
import type { PoseValue } from '../../model/spec';
import type { CalibResultMsg, CalibStatusMsg } from '../../transport';
import type { Vec2 } from '../../model/fieldGeometry';
import { toDegrees } from '../../model/fieldGeometry';
import type { TeamColor } from '../../model/ir';
import { FieldView } from '../Field/FieldView';
import './CalibPanel.css';

/** 采样点列表最多展示多少条 */
const MAX_LIST = 50;

/** 标定器的 UI 状态（由 `calib.status` / `calib.result` 驱动） */
export interface CalibUiState {
  /** 是否正在采样 */
  readonly recording: boolean;
  /** 已采样点数 */
  readonly samples: number;
  /** 已用时间（ms） */
  readonly elapsedMs: number;
  /** 最近一次 export 得到的轨迹（`null` = 还没导出过） */
  readonly poses: readonly PoseValue[] | null;
}

/** 空的标定状态 */
export const EMPTY_CALIB_STATE: CalibUiState = {
  recording: false,
  samples: 0,
  elapsedMs: 0,
  poses: null,
};

export interface CalibPanelProps {
  /** 标定状态（父组件从 store 传入） */
  calib: CalibUiState;
  /** 我方队伍（决定场地视角） */
  team: TeamColor;
  /** 当前位姿（来自遥测帧） */
  pose: { x: number; y: number; heading: number } | null;
  /** 采样轨迹（用于场地视图叠加；可由 poses 派生） */
  trail: readonly Vec2[];
  /** 开始采样 → 发 `calib.start` */
  onStart: () => void;
  /** 停止采样 → 发 `calib.stop` */
  onStop: () => void;
  /** 导出轨迹 → 发 `calib.export` */
  onExport: () => void;
  /** 插入到当前程序（生成 `motion.followPoses` 节点） */
  onInsert: (node: ProgramNode) => void;
  /** 当前程序（用于定位插入时刻） */
  program: AutoProgram;
  /** 额外的 CSS 类名 */
  className?: string;
}

/** 把 `calib.result` 的 poses 转成 `motion.followPoses` 节点 */
export function buildFollowPosesNode(
  poses: readonly PoseValue[],
  program: AutoProgram,
  id: string,
): ProgramNode {
  // 插入到机器人泳道末尾（不早于 0，不晚于 30s）
  const robotNodes = program.nodes.filter((n) => n.lane === 'robot');
  const start = robotNodes.reduce((acc, n) => Math.max(acc, n.t.start + n.t.dur), 0);
  const startMs = Math.min(AUTONOMOUS_DURATION_MS, Math.max(0, start));

  // 估算时长：按 0.6 的巡航速度粗算，至少 500ms；多给一点余量
  const dist = poses.reduce((acc, p, i) => {
    if (i === 0) return 0;
    const prev = poses[i - 1];
    if (prev === undefined) return acc;
    return acc + Math.hypot(p.x - prev.x, p.y - prev.y);
  }, 0);
  const durMs = Math.max(500, Math.round((dist / 0.6) * 1000));

  const node = newNode('motion.followPoses', {
    id,
    lane: 'robot',
    t: { start: startMs, dur: durMs, durKind: 'estimated' },
    title: 'CALIB_FOLLOW',
  });
  return {
    ...node,
    params: {
      ...node.params,
      poses: poses.map((p) => ({ x: p.x, y: p.y, heading: p.heading })),
      speed: 0.6,
    },
  };
}

/**
 * 标定器面板。
 */
export function CalibPanel(props: CalibPanelProps): ReactElement {
  const { calib, team, pose, trail, onStart, onStop, onExport, onInsert, program, className } = props;

  // 已用时的本地秒表：`calib.elapsedMs` 是服务端权威值，但只在 status 消息到达时更新，
  // 这里用它作为基准 + 本地 rAF 补间，保证「已用时」是连续跳动的。
  const [tickMs, setTickMs] = useState(calib.elapsedMs);
  const anchorRef = useRef<{ base: number; wall: number }>({ base: calib.elapsedMs, wall: 0 });

  useEffect(() => {
    anchorRef.current = { base: calib.elapsedMs, wall: performance.now() };
    setTickMs(calib.elapsedMs);
  }, [calib.elapsedMs]);

  useEffect(() => {
    if (!calib.recording) return;
    let raf = 0;
    const loop = (): void => {
      const { base, wall } = anchorRef.current;
      setTickMs(base + (performance.now() - wall));
      raf = requestAnimationFrame(loop);
    };
    raf = requestAnimationFrame(loop);
    return () => {
      cancelAnimationFrame(raf);
    };
  }, [calib.recording]);

  /** 导出的轨迹转成场地点列 */
  const exportedTrail = useMemo<Vec2[]>(() => {
    const poses = calib.poses;
    if (poses === null) return [];
    return poses.map((p) => [p.x, p.y] as const);
  }, [calib.poses]);

  /** 场地视图用：有导出轨迹就显示导出轨迹，否则显示实时采样轨迹 */
  const viewTrail = exportedTrail.length >= 2 ? exportedTrail : trail;

  /** 列表：最后 50 条（倒序，最新在上） */
  const recent = useMemo<Vec2[]>(() => {
    const src = exportedTrail.length > 0 ? exportedTrail : trail;
    return src.slice(-MAX_LIST).reverse();
  }, [exportedTrail, trail]);

  const handleInsert = useCallback(() => {
    const poses = calib.poses;
    if (poses === null || poses.length === 0) return;
    const id = `calib${Date.now().toString(36).slice(-4)}`;
    onInsert(buildFollowPosesNode(poses, program, id));
  }, [calib.poses, onInsert, program]);

  const hasExport = calib.poses !== null && calib.poses.length > 0;

  return (
    <div className={`calib-panel${className === undefined ? '' : ` ${className}`}`}>
      {/* ---------- 左侧：控制 + 读数 ---------- */}
      <div className="cp-left">
        <div className="cp-honest-note">
          <strong>FTC 是纯里程计，无外部真值。</strong>
          本标定器录的是<strong>相对轨迹</strong>：手动推机器人短距离慢推基本准确，快推或打滑会漂，
          而且无法知道漂了多少。真值只能靠场地几何反证（推到已知边线，检查读数是否在 72in 附近）。
        </div>

        <div className="cp-actions">
          {calib.recording ? (
            <button type="button" className="btn btn--danger cp-big-btn" onClick={onStop}>
              ⏹ 停止采样
            </button>
          ) : (
            <button type="button" className="btn btn--primary cp-big-btn" onClick={onStart}>
              ⏺ 开始采样
            </button>
          )}
          <div className="cp-status">
            <span className={`cp-rec-dot${calib.recording ? ' is-recording' : ''}`} aria-hidden="true" />
            <span className="cp-status-text">
              {calib.recording ? '采样中' : '未采样'}
            </span>
            <span className="cp-status-sep">·</span>
            <span className="mono">{calib.samples} 点</span>
            <span className="cp-status-sep">·</span>
            <span className="mono">{(tickMs / 1000).toFixed(2)}s</span>
          </div>
        </div>

        {/* 实时位姿大数字 */}
        <div className="cp-poses">
          <div className="cp-pose">
            <span className="cp-pose-label">x</span>
            <span className="cp-pose-value">{pose === null ? '—' : pose.x.toFixed(2)}</span>
            <span className="cp-pose-unit">in</span>
          </div>
          <div className="cp-pose">
            <span className="cp-pose-label">y</span>
            <span className="cp-pose-value">{pose === null ? '—' : pose.y.toFixed(2)}</span>
            <span className="cp-pose-unit">in</span>
          </div>
          <div className="cp-pose">
            <span className="cp-pose-label">heading</span>
            <span className="cp-pose-value">
              {pose === null ? '—' : toDegrees(pose.heading).toFixed(1)}
            </span>
            <span className="cp-pose-unit">°</span>
          </div>
        </div>

        {/* 导出 / 插入 */}
        <div className="cp-export">
          <button type="button" className="btn btn--ghost" onClick={onExport} disabled={calib.samples === 0}>
            导出轨迹
          </button>
          <button
            type="button"
            className="btn btn--primary"
            onClick={handleInsert}
            disabled={!hasExport}
            title={hasExport ? '生成 motion.followPoses 节点并插入机器人泳道末尾' : '先导出轨迹'}
          >
            插入到当前程序
          </button>
          {hasExport ? <span className="cp-export-count mono">{calib.poses?.length ?? 0} 点</span> : null}
        </div>

        {/* 打锚点：占位 */}
        <div className="cp-anchor">
          <button type="button" className="btn btn--ghost" disabled title="需视觉锚定，暂未实现">
            ⚓ 打锚点
          </button>
          <span className="cp-anchor-note">
            需视觉锚定，暂未实现（用 AprilTag / 视觉测量值覆盖里程计值，见 README §3.5）
          </span>
        </div>

        {/* 采样点列表 */}
        <div className="cp-list-head">
          <span>采样点</span>
          <span className="mono dim">
            {exportedTrail.length > 0
              ? `导出 ${exportedTrail.length} 点`
              : `实时 ${trail.length} 点`}
          </span>
        </div>
        <ol className="cp-list">
          {recent.map((p, i) => (
            <li key={`${i}-${p[0].toFixed(2)}-${p[1].toFixed(2)}`} className="cp-list-item mono">
              <span className="cp-list-idx">{recent.length - i}</span>
              <span>{p[0].toFixed(2)}</span>
              <span>{p[1].toFixed(2)}</span>
            </li>
          ))}
          {recent.length === 0 ? (
            <li className="cp-list-empty">暂无采样点 —— 点「开始采样」后手动推动机器人</li>
          ) : null}
        </ol>
        {trail.length > MAX_LIST ? (
          <div className="cp-list-more dim">仅显示最后 {MAX_LIST} 条，共 {trail.length} 条</div>
        ) : null}
      </div>

      {/* ---------- 右侧：小场地视图 ---------- */}
      <div className="cp-right">
        <FieldView
          team={team}
          pose={pose}
          trail={viewTrail}
          allyPose={null}
          showLabels={false}
          showPlan={false}
          robotLabel="标定"
        />
      </div>
    </div>
  );
}

/** 从 `calib.status` 消息提取 UI 状态（保留上一次的 poses） */
export function applyCalibStatus(prev: CalibUiState, msg: CalibStatusMsg): CalibUiState {
  return {
    recording: msg.recording,
    samples: msg.samples,
    elapsedMs: msg.elapsedMs,
    poses: prev.poses,
  };
}

/** 从 `calib.result` 消息提取 UI 状态（轨迹已导出，停止采样） */
export function applyCalibResult(prev: CalibUiState, msg: CalibResultMsg): CalibUiState {
  return {
    recording: prev.recording,
    samples: prev.samples,
    elapsedMs: prev.elapsedMs,
    poses: msg.poses,
  };
}

export default CalibPanel;
