/**
 * 运行视图 —— `mode === 'run'` 时的主界面。
 *
 * 布局：
 * ```
 * ┌──────────────┬──────────────────────┐
 * │              │                      │
 * │ StatusPanel  │      FieldView       │
 * │              │                      │
 * ├──────────────┴──────────────────────┤
 * │         TimelinePlayback            │
 * └─────────────────────────────────────┘
 * ```
 * 左 `StatusPanel`、下 `TimelinePlayback`、右 `FieldView`；
 * `mode === 'calib'` 时整个换成 `CalibPanel`。
 *
 * 数据流：外部（`App` 之类）把 20Hz 遥测帧 `frame`、录制 `trace` 喂进来；
 * 回放时刻由本组件自己持有（默认跟随实时帧的 `ms`，一旦拖动就切到回放模式）。
 */

import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type { ReactElement } from 'react';
import type { AllyZoneRecipe, AutoProgram, ProgramNode, TeamColor } from '../model/ir';
import { activeNodeAt } from '../model/timeline';
import type { TelemetryMsg, TraceSample } from '../transport';
import { sampleTrace } from '../transport';
import type { Vec2 } from '../model/fieldGeometry';
import { FieldView } from './Field/FieldView';
import { StatusPanel } from './Status/StatusPanel';
import { TimelinePlayback } from './Status/TimelinePlayback';
import { CalibPanel, type CalibUiState } from './Calib/CalibPanel';
import type { TransportKind, TransportStatus } from '../transport';
import { LiveBadge } from './Status/LiveBadge';
import './RunView.css';

export interface RunViewProps {
  /** 当前模式 */
  mode: 'run' | 'calib';
  /** 当前程序 */
  program: AutoProgram;
  /** 最新遥测帧 */
  frame: TelemetryMsg | null;
  /** 已录制 trace */
  trace: TraceSample[];
  /** 标定 UI 状态 */
  calib: CalibUiState;
  /** 我方队伍 */
  team: TeamColor;
  /** 通道状态（右上角徽标） */
  transportKind: TransportKind;
  linkStatus: TransportStatus;
  /** 标定动作 */
  onCalibStart: () => void;
  onCalibStop: () => void;
  onCalibExport: () => void;
  /** 把节点插入当前程序（由调用方给 store 的 `insertCalibNode`） */
  onInsertNode: (node: ProgramNode) => void;
  /** 可选的禁区覆盖 */
  allyZones?: readonly AllyZoneRecipe[];
  /**
   * 受控回放时刻（可选）。
   * - 传了：本组件不自己管时间轴，一切以 `seekMs` / `replaying` / 回调为准；
   * - 没传：退化为自管（兼容早期用法）。
   */
  seekMs?: number;
  /** 受控回放态（配合 `seekMs`） */
  replaying?: boolean;
  /** 拖动时间轴（受控模式） */
  onSeek?: (ms: number) => void;
  /** 回到实时（受控模式） */
  onBackToLive?: () => void;
  /** 回放反推出的节点 id（受控模式） */
  onReplayNodeChange?: (id: string | null) => void;
  /** 额外的 CSS 类名 */
  className?: string;
}

/** 由时间点取出场地点列 */
function sliceTrail(samples: readonly TraceSample[], endMs: number, windowMs = 3000): Vec2[] {
  const from = endMs - windowMs;
  const out: Vec2[] = [];
  for (const s of samples) {
    if (s.ms < from) continue;
    if (s.ms > endMs) break;
    out.push([s.x, s.y] as const);
  }
  return out;
}

/**
 * 运行 / 回放视图。
 */
export function RunView(props: RunViewProps): ReactElement {
  const {
    mode,
    program,
    frame,
    trace,
    calib,
    team,
    transportKind,
    linkStatus,
    onCalibStart,
    onCalibStop,
    onCalibExport,
    onInsertNode,
    allyZones,
    seekMs: seekMsProp,
    replaying: replayingProp,
    onSeek,
    onBackToLive,
    onReplayNodeChange,
    className,
  } = props;

  /* ---------------------------------------------------------------- 时刻 / 回放态
   * 两种工作方式：
   * - **受控**（传了 `seekMs`）：一切以 props 为准，本组件不持有时间；
   * - **非受控**（没传）：内部持有 `seekMs`，帧到就跟随（默认行为）。
   */
  const controlled = seekMsProp !== undefined;

  const [innerMs, setInnerMs] = useState(0);
  const [innerNodeId, setInnerNodeId] = useState<string | null>(null);
  const followLiveRef = useRef(true);

  /** 跟随实时：帧一到就把时刻同步过去（仅非受控） */
  useEffect(() => {
    if (controlled) return;
    if (!followLiveRef.current) return;
    if (frame !== null) setInnerMs(frame.ms);
  }, [frame, controlled]);

  /** 拖动：立刻停止跟随实时 */
  const handleSeek = useCallback(
    (ms: number) => {
      if (onSeek !== undefined) {
        onSeek(ms);
        return;
      }
      followLiveRef.current = false;
      setInnerMs(ms);
    },
    [onSeek],
  );

  /** 回到实时 */
  const backToLive = useCallback(() => {
    if (onBackToLive !== undefined) {
      onBackToLive();
      return;
    }
    followLiveRef.current = true;
    setInnerMs(frame?.ms ?? 0);
    setInnerNodeId(null);
  }, [onBackToLive, frame]);

  const seekMs = controlled ? seekMsProp : innerMs;
  const replaying = controlled ? replayingProp ?? false : !followLiveRef.current;

  const setReplayNodeId = useCallback(
    (id: string | null) => {
      onReplayNodeChange?.(id);
      setInnerNodeId(id);
    },
    [onReplayNodeChange],
  );

  /** 当前位姿：回放时从 trace 插值，实时时直接用帧 */
  const displayPose = useMemo<{ x: number; y: number; heading: number } | null>(() => {
    if (replaying) {
      if (trace.length === 0) return null;
      const s = sampleTrace(trace, seekMs);
      return { x: s.x, y: s.y, heading: s.heading };
    }
    if (frame === null) return null;
    return { x: frame.x, y: frame.y, heading: frame.heading };
  }, [replaying, trace, seekMs, frame]);

  /** 轨迹：回放时按时间窗从 trace 切，实时时优先用帧自带的 trail */
  const displayTrail = useMemo<Vec2[]>(() => {
    if (replaying) return sliceTrail(trace, seekMs);
    if (frame?.trail !== undefined && frame.trail.length > 0) {
      return frame.trail.map((p) => [p[0], p[1]] as const);
    }
    return sliceTrail(trace, frame?.ms ?? 0);
  }, [replaying, trace, seekMs, frame]);

  /** 队友推定位置：用活动 zone 的质心 + 起点朝向（CONTRACT §4.3：只能推定） */
  const allyPose = useMemo<{ x: number; y: number; heading: number } | null>(() => {
    const zones = allyZones ?? program.allyZones;
    const now = replaying ? seekMs : frame?.ms ?? 0;
    const active = zones.filter((z) => now >= z.startMs && now <= z.endMs);
    if (active.length === 0) return null;
    // 取第一个活动 zone 的质心作为推定位置（朝向保守取 0）
    const zone = active[0];
    if (zone === undefined || zone.poly.length === 0) return null;
    let sx = 0;
    let sy = 0;
    for (const p of zone.poly) {
      sx += p[0];
      sy += p[1];
    }
    return { x: sx / zone.poly.length, y: sy / zone.poly.length, heading: 0 };
  }, [allyZones, program.allyZones, replaying, seekMs, frame]);

  /** 回放时按 ms 反推节点（供状态面板高亮；节点 id 由 TimelinePlayback 回调上来） */
  const replayActiveNode = useMemo(
    () => (replaying ? activeNodeAt(program, seekMs) : undefined),
    [replaying, program, seekMs],
  );

  const effectiveNodeId = replaying ? innerNodeId ?? replayActiveNode?.id ?? null : null;

  const effectiveNowMs = replaying ? seekMs : frame?.ms ?? 0;

  // ---- calib 模式 ----
  if (mode === 'calib') {
    return (
      <div className={`run-view${className === undefined ? '' : ` ${className}`}`}>
        <div className="run-calib">
          <CalibPanel
            calib={calib}
            team={team}
            pose={displayPose}
            trail={displayTrail}
            onStart={onCalibStart}
            onStop={onCalibStop}
            onExport={onCalibExport}
            onInsert={onInsertNode}
            program={program}
          />
        </div>
      </div>
    );
  }

  // ---- run 模式 ----
  return (
    <div className={`run-view${className === undefined ? '' : ` ${className}`}`}>
      <div className="run-top">
        <aside className="run-status panel" aria-label="自动程序状态">
          <div className="panel-header">
            <span className="panel-title">运行状态</span>
            <span className="run-header-right">
              {replaying ? (
                <button type="button" className="btn btn--sm btn--ghost" onClick={backToLive}>
                  回到实时
                </button>
              ) : null}
              <LiveBadge transportKind={transportKind} status={linkStatus} />
            </span>
          </div>
          <div className="panel-body">
            <StatusPanel
              frame={frame}
              program={program}
              currentNodeId={replaying ? effectiveNodeId : undefined}
              replay={replaying}
            />
          </div>
        </aside>

        <section className="run-field panel" aria-label="场地">
          <div className="panel-header">
            <span className="panel-title">{replaying ? '场地 · 回放' : '场地 · 实时'}</span>
            <span className="run-header-right mono dim">
              {(effectiveNowMs / 1000).toFixed(2)}s
            </span>
          </div>
          <div className="panel-body panel-body--flush run-field-body">
            <FieldView
              team={team}
              pose={displayPose}
              trail={displayTrail}
              allyPose={allyPose}
              allyZoneActive={allyPose !== null}
              program={program}
              nowMs={effectiveNowMs}
              allyZones={allyZones}
              robotLabel="我方"
            />
          </div>
        </section>
      </div>

      <div className="run-bottom">
        <TimelinePlayback
          samples={trace}
          program={program}
          ms={effectiveNowMs}
          onSeek={handleSeek}
          onNodeChange={setReplayNodeId}
          replay={replaying}
        />
      </div>
    </div>
  );
}

export default RunView;
