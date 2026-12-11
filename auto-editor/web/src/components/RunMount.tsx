/**
 * 运行态挂载器 —— `App` 只需要放这几个组件，它们自己完成：
 * 1. 建传输连接（`useRuntimeLink`），把遥测 / trace / calib 灌进 store；
 * 2. 从 store 取 `mode`、`program`、`frame`、`trace`、`calib`；
 * 3. 把标定按钮映射成 `calib.start` / `calib.stop` / `calib.export` 消息；
 * 4. 按 `mode` 渲染场地 / 标定面板。
 *
 * `App` 的骨架把「场地」和「标定」放在同一个 panel 里（`editor-main` 的中间列、
 * `editor-center` 的第二行），所以这里提供**多个粒度**：
 * - `<RuntimeProvider>`：只建连接 + 持有回放时刻，不渲染任何可见内容；
 * - `<FieldMount>`：场地面板（run / edit 模式用）；
 * - `<CalibMount>`：标定面板（calib 模式用）；
 * - `<StatusMount>`：状态条里的连接徽标；
 * - `<RunStandalone>`：整块运行视图（左状态 / 下回放 / 右场地），供独立页面用。
 *
 * 之所以拆开：`App` 的 grid 已有自己的 panel 边框与滚动，塞整块 `RunView` 会
 * 出现双层边框与双滚动条。
 */

import { createContext, useCallback, useContext, useEffect, useMemo, useRef, useState } from 'react';
import type { ReactElement, ReactNode } from 'react';
import type { ClientMessage } from '../transport';
import type { ProgramNode } from '../model/ir';
import { useEditor } from '../store/editor';
import { RunView } from './RunView';
import { FieldView } from './Field/FieldView';
import { CalibPanel } from './Calib/CalibPanel';
import { LiveBadge } from './Status/LiveBadge';
import { useRuntimeLink } from './Status/useRuntimeLink';
import { sampleTrace } from '../transport';
import type { Vec2 } from '../model/fieldGeometry';
import { activeNodeAt } from '../model/timeline';
import './RunView.css';

/** 运行态上下文：发送函数 + 当前应显示的时刻 */
interface RuntimeContextValue {
  /** 向服务端发消息 */
  send: (msg: ClientMessage) => void;
  /** 当前应显示的时刻（实时=最新帧的 ms，回放=拖动值） */
  nowMs: number;
  /** 是否处于回放 */
  replaying: boolean;
  /** 进入回放（拖动时间轴时调用） */
  seek: (ms: number) => void;
  /** 回到实时 */
  backToLive: () => void;
  /** 回放时反推的节点 id（未回放时为 null） */
  replayNodeId: string | null;
  /** 回放时由 `TimelinePlayback` 回调设置节点 id */
  setReplayNodeId: (id: string | null) => void;
}

const RuntimeContext = createContext<RuntimeContextValue | null>(null);

/**
 * 取运行态上下文。
 *
 * **故意不抛错**：`FieldMount` / `CalibMount` 可能被放在 `<RuntimeProvider>` 之外
 * （比如集成时忘了包一层），这时退化成「无实时数据」的静态视图，而不是白屏。
 * 代价是那种情况下不显示实时位姿 —— 但界面还在，问题一眼可见。
 */
export function useRuntime(): RuntimeContextValue {
  const ctx = useContext(RuntimeContext);
  if (ctx !== null) return ctx;
  return FALLBACK_RUNTIME;
}

/** Provider 缺失时的降级值：没有实时数据，也没有回放 */
const FALLBACK_RUNTIME: RuntimeContextValue = {
  send: (): void => {
    /* 无连接：静默丢弃 */
  },
  nowMs: 0,
  replaying: false,
  seek: (): void => {
    /* noop */
  },
  backToLive: (): void => {
    /* noop */
  },
  replayNodeId: null,
  setReplayNodeId: (): void => {
    /* noop */
  },
};

/** 由时间窗切出场地点列（默认回看 3s，对应 `TRAIL_MAX_FRAMES=150` ≈ 20Hz×7.5s，取保守值） */
function sliceTrail(
  samples: readonly { ms: number; x: number; y: number }[],
  endMs: number,
  windowMs = 3000,
): Vec2[] {
  const from = endMs - windowMs;
  const out: Vec2[] = [];
  for (const s of samples) {
    if (s.ms < from) continue;
    if (s.ms > endMs) break;
    out.push([s.x, s.y] as const);
  }
  return out;
}

/** 由 zone 的多边形算质心（队友推定位置用；CONTRACT §4.3：队友位姿不可得，只能推定） */
function zoneCentroid(poly: readonly (readonly [number, number])[]): { x: number; y: number } | null {
  if (poly.length === 0) return null;
  let sx = 0;
  let sy = 0;
  for (const p of poly) {
    sx += p[0];
    sy += p[1];
  }
  return { x: sx / poly.length, y: sy / poly.length };
}

// ---------------------------------------------------------------- Provider

export interface RuntimeProviderProps {
  children: ReactNode;
}

/**
 * 建立传输连接并持有回放时刻。**在 App 顶层放一次**，包住所有 Mount。
 */
export function RuntimeProvider({ children }: RuntimeProviderProps): ReactElement {
  const { state, dispatch, program, frame, calib } = useEditor();
  const { send } = useRuntimeLink(dispatch, state.transportKind, calib);

  const [seekMs, setSeekMs] = useState(0);
  const [manualNodeId, setManualNodeId] = useState<string | null>(null);
  const followLiveRef = useRef(true);

  // 实时帧到达：跟随模式就同步时刻
  useEffect(() => {
    if (!followLiveRef.current) return;
    if (frame !== null) setSeekMs(frame.ms);
  }, [frame]);

  const seek = useCallback((ms: number) => {
    followLiveRef.current = false;
    setSeekMs(ms);
  }, []);

  const backToLive = useCallback(() => {
    followLiveRef.current = true;
    setSeekMs(frame?.ms ?? 0);
    setManualNodeId(null);
  }, [frame]);

  const replaying = !followLiveRef.current;
  const nowMs = replaying ? seekMs : frame?.ms ?? 0;

  // 回放时按 ms 反推节点；`TimelinePlayback` 的 `onNodeChange` 比 effect 晚一拍，
  // 用反推值兜底，保证状态面板高亮永远跟得上。
  const derivedNode = useMemo(
    () => (replaying ? activeNodeAt(program, nowMs) : undefined),
    [replaying, program, nowMs],
  );
  const replayNodeId = replaying ? manualNodeId ?? derivedNode?.id ?? null : null;

  const value = useMemo<RuntimeContextValue>(
    () => ({
      send,
      nowMs,
      replaying,
      seek,
      backToLive,
      replayNodeId,
      setReplayNodeId: setManualNodeId,
    }),
    [send, nowMs, replaying, seek, backToLive, replayNodeId],
  );

  return <RuntimeContext.Provider value={value}>{children}</RuntimeContext.Provider>;
}

// ---------------------------------------------------------------- FieldMount

export interface FieldMountProps {
  /** 额外的 CSS 类名 */
  className?: string;
}

/**
 * 场地面板：`edit` / `run` 两种模式共用（编辑时也能看场地）。
 * 自动读取 store 的最新帧 / trace / 程序。
 */
export function FieldMount({ className }: FieldMountProps): ReactElement {
  const { program, frame, trace } = useEditor();
  const { nowMs, replaying } = useRuntime();

  const displayPose = useMemo<{ x: number; y: number; heading: number } | null>(() => {
    if (replaying) {
      if (trace.length === 0) return null;
      const s = sampleTrace(trace, nowMs);
      return { x: s.x, y: s.y, heading: s.heading };
    }
    if (frame === null) return null;
    return { x: frame.x, y: frame.y, heading: frame.heading };
  }, [replaying, trace, nowMs, frame]);

  const displayTrail = useMemo<Vec2[]>(() => {
    if (replaying) return sliceTrail(trace, nowMs);
    if (frame?.trail !== undefined && frame.trail.length > 0) {
      return frame.trail.map((p) => [p[0], p[1]] as const);
    }
    return sliceTrail(trace, frame?.ms ?? 0);
  }, [replaying, trace, nowMs, frame]);

  /** 队友推定位置：取第一个激活 zone 的质心（朝向保守取 0） */
  const allyPose = useMemo<{ x: number; y: number; heading: number } | null>(() => {
    const active = program.allyZones.filter((z) => nowMs >= z.startMs && nowMs <= z.endMs);
    if (active.length === 0) return null;
    const zone = active[0];
    if (zone === undefined) return null;
    const c = zoneCentroid(zone.poly);
    if (c === null) return null;
    return { x: c.x, y: c.y, heading: 0 };
  }, [program.allyZones, nowMs]);

  return (
    <div className={`mount-field${className === undefined ? '' : ` ${className}`}`}>
      <FieldView
        team={program.teamColor}
        pose={displayPose}
        trail={displayTrail}
        allyPose={allyPose}
        allyZoneActive={allyPose !== null}
        program={program}
        nowMs={nowMs}
        robotLabel={replaying ? '我方 · 回放' : '我方'}
      />
      {replaying ? <div className="mount-replay-flag">回放模式（录制数据）</div> : null}
    </div>
  );
}

// ---------------------------------------------------------------- CalibMount

export interface CalibMountProps {
  /** 额外的 CSS 类名 */
  className?: string;
}

/**
 * 标定面板。按钮通过 `send` 触发 `calib.*` 消息，`store.calib` 由传输桥回填。
 */
export function CalibMount({ className }: CalibMountProps): ReactElement {
  const { program, frame, trace, calib, setCalib, insertCalibNode } = useEditor();
  const { send, nowMs, replaying } = useRuntime();

  const sendRef = useRef(send);
  useEffect(() => {
    sendRef.current = send;
  }, [send]);

  const onStart = useCallback(() => {
    sendRef.current({ type: 'calib.start' });
    setCalib({ recording: true, samples: 0, elapsedMs: 0, poses: [] });
  }, [setCalib]);

  const onStop = useCallback(() => {
    sendRef.current({ type: 'calib.stop' });
    setCalib({ recording: false });
  }, [setCalib]);

  const onExport = useCallback(() => {
    sendRef.current({ type: 'calib.export', name: `${program.name}-calib` });
  }, [program.name]);

  const onInsert = useCallback(
    (node: ProgramNode) => {
      insertCalibNode(node);
    },
    [insertCalibNode],
  );

  /** 当前位姿：采样中优先用实时帧，回放时从 trace 插值 */
  const pose = useMemo<{ x: number; y: number; heading: number } | null>(() => {
    if (replaying) {
      if (trace.length === 0) return null;
      const s = sampleTrace(trace, nowMs);
      return { x: s.x, y: s.y, heading: s.heading };
    }
    if (frame === null) return null;
    return { x: frame.x, y: frame.y, heading: frame.heading };
  }, [replaying, trace, nowMs, frame]);

  /** 采样轨迹：优先用后端回来的 poses，否则用 trace 时间窗 */
  const trail = useMemo<Vec2[]>(() => {
    const poses = calib.poses;
    if (poses !== null && poses.length > 0) return poses.map((p) => [p.x, p.y] as const);
    return sliceTrail(trace, nowMs, 5000);
  }, [calib.poses, trace, nowMs]);

  return (
    <div className={`mount-calib${className === undefined ? '' : ` ${className}`}`}>
      <CalibPanel
        calib={calib}
        team={program.teamColor}
        pose={pose}
        trail={trail}
        onStart={onStart}
        onStop={onStop}
        onExport={onExport}
        onInsert={onInsert}
        program={program}
      />
    </div>
  );
}

// ---------------------------------------------------------------- StatusMount

export interface StatusMountProps {
  /** 额外的 CSS 类名 */
  className?: string;
}

/** 状态条徽标：把 store 的 `linkStatus` 映射成 `TransportStatus` */
export function StatusMount({ className }: StatusMountProps): ReactElement {
  const { state } = useEditor();
  const status = state.linkStatus === 'online' ? 'open' : state.linkStatus === 'connecting' ? 'connecting' : 'closed';
  return (
    <span className={`mount-status${className === undefined ? '' : ` ${className}`}`}>
      <LiveBadge transportKind={state.transportKind} status={status} compact />
    </span>
  );
}

// ---------------------------------------------------------------- RunStandalone

export interface RunStandaloneProps {
  /** 额外的 CSS 类名 */
  className?: string;
}

/**
 * 独立的整块运行视图（左侧状态 / 下方回放 / 右侧场地）。
 * `App` 的骨架不需要它；给「全屏运行」这类页面用。
 */
export function RunStandalone({ className }: RunStandaloneProps): ReactElement {
  const { state, program, frame, trace, calib, insertCalibNode } = useEditor();
  const { send, nowMs, replaying, seek, setReplayNodeId, backToLive } = useRuntime();

  const onCalibStart = useCallback(() => send({ type: 'calib.start' }), [send]);
  const onCalibStop = useCallback(() => send({ type: 'calib.stop' }), [send]);
  const onCalibExport = useCallback(
    () => send({ type: 'calib.export', name: `${program.name}-calib` }),
    [send, program.name],
  );

  return (
    <RunView
      mode={state.mode === 'calib' ? 'calib' : 'run'}
      program={program}
      frame={frame}
      trace={trace}
      calib={calib}
      team={program.teamColor}
      transportKind={state.transportKind}
      linkStatus={state.linkStatus === 'online' ? 'open' : state.linkStatus === 'connecting' ? 'connecting' : 'closed'}
      onCalibStart={onCalibStart}
      onCalibStop={onCalibStop}
      onCalibExport={onCalibExport}
      onInsertNode={insertCalibNode}
      seekMs={nowMs}
      replaying={replaying}
      onSeek={seek}
      onBackToLive={backToLive}
      onReplayNodeChange={setReplayNodeId}
      className={className}
    />
  );
}
