/**
 * 时间轴编辑器 —— 本项目最核心的组件。
 *
 * 结构与坐标系（**所有几何都来自 `model/timeline`，本文件不另算一套**）：
 * ```
 * .tl-root
 * ├─ .tl-tools           缩放 / 点选插入开关 / 播放头读数
 * ├─ .tl-body (flex)
 * │  ├─ .tl-gutter       泳道名，固定不横向滚动；顶部留 RULER_HEIGHT 与标尺对齐
 * │  └─ .tl-scroll       横向滚动容器（Ctrl+滚轮缩放、空白拖动平移）
 * │     └─ .tl-content   width = contentWidth
 * │        ├─ Ruler
 * │        └─ .tl-lanes  height = layout.height；**坐标原点 = 时间轴内容区**
 * │           ├─ .tl-lane × 3（背景 + 100ms 网格 + ally 色块 + 节点块）
 * │           ├─ EdgeLayer（SVG 覆盖，pointer-events:none，内部自己开命中区）
 * │           └─ Playhead（绝对定位，向上跨越标尺）
 * └─ BudgetBar
 * ```
 *
 * 拖拽会话放在 `ref`（`pointermove` 每帧都触发的量不该进 React state），
 * 只有「哪块在拖」「临时边终点」「落点提示」这些视觉反馈才用 state。
 */

import {
  useCallback,
  useEffect,
  useMemo,
  useRef,
  useState,
  type DragEvent as ReactDragEvent,
  type MouseEvent as ReactMouseEvent,
  type PointerEvent as ReactPointerEvent,
  type ReactElement,
} from 'react';
import { AUTONOMOUS_DURATION_MS, LANES, nodeById, robotLaneNominalMs } from '../../model/ir';
import type { AllyZoneRecipe, AutoProgram, Lane, ProgramNode } from '../../model/ir';
import {
  RULER_HEIGHT,
  applyDrag,
  clampMs,
  hitTest,
  msToPx,
} from '../../model/timeline';
import type { TimelineLayout } from '../../model/timeline';
import { findSpec } from '../../model/spec';
import { useEditor } from '../../store/editor';
import { readActionIdFromDrop } from '../Palette/Palette';
import { createNodeFromAction, laneIsEditable } from '../shared/program';
import { fmtMs, fmtSec } from '../shared/format';
import NodeBlock, { type GrabMode } from './NodeBlock';
import EdgeLayer from './EdgeLayer';
import Ruler from './Ruler';
import Playhead from './Playhead';
import BudgetBar from './BudgetBar';
import './Timeline.css';

/** 拖拽吸附网格（需求：100ms） */
const SNAP_MS = 100;

/** 节点最小时长（需求：100ms） */
const MIN_DUR_MS = 100;

/** 缩放范围（需求：0.01 ~ 0.2 px/ms）。store 层允许更宽，这里按需求收紧。 */
const ZOOM_MIN = 0.01;
const ZOOM_MAX = 0.2;

/** Ctrl+滚轮每档的缩放倍率 */
const ZOOM_STEP = 1.12;

/** 泳道色（作为 CSS 变量名传给 NodeBlock） */
const LANE_COLOR: Record<Lane, string> = {
  robot: '--lane-robot',
  path: '--lane-path',
  ally: '--lane-ally',
};

/** ally 色块抓取模式 */
type ZoneEdge = 'left' | 'right' | 'body';

/** 拖拽会话（一次性结束，不跨渲染） */
type DragSession =
  | {
      kind: 'node';
      nodeId: string;
      mode: GrabMode;
      originClientX: number;
      originStart: number;
      originDur: number;
      moved: boolean;
    }
  | { kind: 'pan'; originClientX: number; originScrollLeft: number; moved: boolean }
  | { kind: 'edge'; from: string; moved: boolean }
  | {
      kind: 'zone';
      zone: AllyZoneRecipe;
      edge: ZoneEdge;
      originClientX: number;
      originStart: number;
      originEnd: number;
      moved: boolean;
    };

export interface TimelineProps {
  /** 额外的 CSS 类名 */
  className?: string;
}

export default function Timeline({ className }: TimelineProps): ReactElement {
  const {
    state,
    program,
    registry,
    issues,
    layout,
    selectNode,
    selectZone,
    selectEdge,
    addNode,
    deleteNode,
    deleteEdge,
    updateNode,
    addEdge,
    updateAllyZone,
    setPxPerMs,
    setPlayhead,
    setClickToAdd,
    undo,
    redo,
  } = useEditor();

  const { pxPerMs, selectedNodeId, selectedZoneId, selectedEdge, clickToAdd, paletteActionId, playheadMs } = state;

  // ---------------------------------------------------------------- refs
  const scrollRef = useRef<HTMLDivElement | null>(null);
  const lanesRef = useRef<HTMLDivElement | null>(null);
  const dragRef = useRef<DragSession | null>(null);

  /**
   * 事件处理器里要读的「最新值」。
   *
   * 全局 `pointermove` 监听只挂一次（依赖数组里不含 layout），否则每帧都要
   * remove/add 监听，既浪费也容易在快速拖动时丢 `pointerup`。
   */
  const live = useRef({ pxPerMs, layout });
  live.current = { pxPerMs, layout };

  const api = useRef({ updateNode, updateAllyZone, addEdge, deleteEdge, selectZone, selectNode, selectEdge, setPlayhead });
  api.current = { updateNode, updateAllyZone, addEdge, deleteEdge, selectZone, selectNode, selectEdge, setPlayhead };

  // ---------------------------------------------------------------- state
  const [draggingId, setDraggingId] = useState<string | null>(null);
  const [pending, setPending] = useState<{ from: string; x: number; y: number } | null>(null);
  const [hoveredEdge, setHoveredEdge] = useState<{ from: string; index: number } | null>(null);
  const [dropHint, setDropHint] = useState<{ lane: Lane; ms: number } | null>(null);

  // ---------------------------------------------------------------- 派生
  /** 内容区宽度：至少铺满 30s，右侧多留 40px 方便拖最后一块 */
  const contentWidth = useMemo(
    () => Math.max(layout.width, AUTONOMOUS_DURATION_MS * pxPerMs) + 40,
    [layout.width, pxPerMs],
  );

  /** 有 error 的节点（块描红） */
  const errorNodeIds = useMemo(() => {
    const set = new Set<string>();
    for (const i of issues) {
      if (i.level === 'error' && i.nodeId !== undefined) set.add(i.nodeId);
    }
    return set;
  }, [issues]);

  /** 回放时刻所在的 robot 节点（画高亮） */
  const playingNodeId = useMemo(() => {
    const hits = program.nodes
      .filter((n) => n.lane === 'robot' && playheadMs >= n.t.start && playheadMs < n.t.start + n.t.dur)
      .sort((a, b) => b.t.start - a.t.start);
    return hits[0]?.id;
  }, [program.nodes, playheadMs]);

  const usedMs = useMemo(() => robotLaneNominalMs(program), [program]);
  const canEdit = laneIsEditable;

  // ---------------------------------------------------------------- 坐标
  /** 相对 `.tl-lanes` 左上角的坐标 = `hitTest` 的输入口径 */
  const contentPoint = useCallback((clientX: number, clientY: number): { x: number; y: number } => {
    const el = lanesRef.current;
    if (el === null) return { x: 0, y: 0 };
    const rect = el.getBoundingClientRect();
    return { x: clientX - rect.left, y: clientY - rect.top };
  }, []);

  // ---------------------------------------------------------------- 全局指针
  useEffect(() => {
    const onMove = (e: PointerEvent): void => {
      const drag = dragRef.current;
      if (drag === null) return;
      const { pxPerMs: px } = live.current;

      if (drag.kind === 'node') {
        const dx = e.clientX - drag.originClientX;
        if (!drag.moved && Math.abs(dx) < 2) return;
        drag.moved = true;
        const node = nodeById(programAnyway(), drag.nodeId);
        if (node === undefined) return;
        // 用「按下瞬间的快照」参与计算，避免每帧累积误差
        const snapshot: ProgramNode = {
          ...node,
          t: { ...node.t, start: drag.originStart, dur: drag.originDur },
        };
        const next = applyDrag(snapshot, drag.mode, dx / px, {
          snapGridMs: SNAP_MS,
          minDurMs: MIN_DUR_MS,
          maxMs: AUTONOMOUS_DURATION_MS,
        });
        if (next.start === node.t.start && next.dur === node.t.dur) return;
        api.current.updateNode(
          drag.nodeId,
          { t: { ...node.t, start: next.start, dur: next.dur } },
          `drag:${drag.nodeId}`,
        );
        return;
      }

      if (drag.kind === 'pan') {
        const el = scrollRef.current;
        if (el === null) return;
        const dx = e.clientX - drag.originClientX;
        if (!drag.moved && Math.abs(dx) < 3) return;
        drag.moved = true;
        el.scrollLeft = drag.originScrollLeft - dx;
        return;
      }

      if (drag.kind === 'edge') {
        const p = contentPoint(e.clientX, e.clientY);
        drag.moved = true;
        setPending({ from: drag.from, x: p.x, y: p.y });
        return;
      }

      // zone
      const dxMs = (e.clientX - drag.originClientX) / px;
      if (!drag.moved && Math.abs(dxMs) < 30) return;
      drag.moved = true;
      const snap = (v: number): number => Math.round(v / SNAP_MS) * SNAP_MS;

      if (drag.edge === 'body') {
        const len = drag.originEnd - drag.originStart;
        const shift = snap(dxMs);
        const start = Math.min(Math.max(0, drag.originStart + shift), AUTONOMOUS_DURATION_MS - len);
        api.current.updateAllyZone({ ...drag.zone, startMs: start, endMs: start + len });
        return;
      }
      if (drag.edge === 'left') {
        const start = Math.min(Math.max(0, snap(drag.originStart + dxMs)), drag.zone.endMs - SNAP_MS);
        api.current.updateAllyZone({ ...drag.zone, startMs: start });
        return;
      }
      const end = Math.max(Math.min(AUTONOMOUS_DURATION_MS, snap(drag.originEnd + dxMs)), drag.zone.startMs + SNAP_MS);
      api.current.updateAllyZone({ ...drag.zone, endMs: end });
    };

    /** 当前程序（避免把 program 塞进依赖数组导致监听重挂） */
    function programAnyway(): AutoProgram {
      return latestProgram.current;
    }

    const onUp = (e: PointerEvent): void => {
      const drag = dragRef.current;
      dragRef.current = null;
      setDraggingId(null);
      setPending(null);
      if (drag === null) return;

      if (drag.kind === 'edge') {
        const p = contentPoint(e.clientX, e.clientY);
        const hit = hitTest(live.current.layout, p);
        if (hit.kind === 'node' && hit.nodeId !== drag.from) {
          api.current.addEdge(drag.from, { to: hit.nodeId, kind: 'onDone' });
        }
        return;
      }

      if (drag.kind === 'zone' && !drag.moved) {
        api.current.selectZone(drag.zone.id);
      }
      // node / pan 的点击选中已在 pointerdown 处理
    };

    const onCancel = (): void => {
      dragRef.current = null;
      setDraggingId(null);
      setPending(null);
    };

    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onUp);
    window.addEventListener('pointercancel', onCancel);
    return () => {
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onUp);
      window.removeEventListener('pointercancel', onCancel);
    };
  }, [contentPoint]);

  /** 最新程序（给上面的 `nodeById` 用；单独持有以免重挂监听） */
  const latestProgram = useRef(program);
  latestProgram.current = program;

  // ---------------------------------------------------------------- 滚轮缩放
  useEffect(() => {
    const el = scrollRef.current;
    if (el === null) return;

    const onWheel = (e: WheelEvent): void => {
      if (!e.ctrlKey && !e.metaKey) return;
      e.preventDefault();
      const oldPx = live.current.pxPerMs;
      const rect = el.getBoundingClientRect();
      const cursorX = e.clientX - rect.left + el.scrollLeft;
      const msUnderCursor = cursorX / oldPx;
      const next = Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, e.deltaY < 0 ? oldPx * ZOOM_STEP : oldPx / ZOOM_STEP));
      if (next === oldPx) return;
      setPxPerMs(next);
      // 让光标下的时刻缩放后仍停在原处
      requestAnimationFrame(() => {
        el.scrollLeft = Math.max(0, msUnderCursor * next - (e.clientX - rect.left));
      });
    };

    el.addEventListener('wheel', onWheel, { passive: false });
    return () => {
      el.removeEventListener('wheel', onWheel);
    };
  }, [setPxPerMs]);

  // ---------------------------------------------------------------- 键盘
  useEffect(() => {
    const onKey = (e: KeyboardEvent): void => {
      const target = e.target as HTMLElement | null;
      const tag = target?.tagName;
      const typing =
        tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || target?.isContentEditable === true;

      // 撤销 / 重做（输入框里让浏览器自己处理）
      if ((e.ctrlKey || e.metaKey) && !typing) {
        const key = e.key.toLowerCase();
        if (key === 'z') {
          e.preventDefault();
          if (e.shiftKey) redo();
          else undo();
          return;
        }
        if (key === 'y') {
          e.preventDefault();
          redo();
          return;
        }
      }

      if (typing) return;

      if (e.key === 'Delete' || e.key === 'Backspace') {
        if (selectedNodeId !== null) {
          e.preventDefault();
          deleteNode(selectedNodeId);
          return;
        }
        if (selectedEdge !== null) {
          e.preventDefault();
          deleteEdge(selectedEdge.from, selectedEdge.index);
          return;
        }
        if (selectedZoneId !== null) {
          e.preventDefault();
          api.current.selectZone(null);
        }
      }
    };

    window.addEventListener('keydown', onKey);
    return () => {
      window.removeEventListener('keydown', onKey);
    };
  }, [selectedNodeId, selectedEdge, selectedZoneId, deleteNode, deleteEdge, undo, redo]);

  // ---------------------------------------------------------------- 节点拖拽
  const handleGrab = useCallback(
    (nodeId: string, mode: GrabMode, e: ReactPointerEvent<HTMLElement>, fromPort: boolean): void => {
      if (fromPort) {
        const p = contentPoint(e.clientX, e.clientY);
        dragRef.current = { kind: 'edge', from: nodeId, moved: false };
        setPending({ from: nodeId, x: p.x, y: p.y });
        return;
      }
      const node = nodeById(program, nodeId);
      if (node === undefined) return;
      dragRef.current = {
        kind: 'node',
        nodeId,
        mode,
        originClientX: e.clientX,
        originStart: node.t.start,
        originDur: node.t.dur,
        moved: false,
      };
      setDraggingId(nodeId);
    },
    [contentPoint, program],
  );

  // ---------------------------------------------------------------- 泳道背景
  const handleLaneDown = (lane: Lane, e: ReactPointerEvent<HTMLDivElement>): void => {
    if (e.button !== 0) return;
    const p = contentPoint(e.clientX, e.clientY);
    const hit = hitTest(layout, p);

    if (hit.kind === 'zone') {
      const zone = program.allyZones.find((z) => z.id === hit.allyZoneId);
      if (zone === undefined) return;
      const zx = msToPx(zone.startMs, pxPerMs);
      const zw = Math.max(4, msToPx(zone.endMs - zone.startMs, pxPerMs));
      const edge: ZoneEdge = p.x <= zx + 5 ? 'left' : p.x >= zx + zw - 5 ? 'right' : 'body';
      dragRef.current = {
        kind: 'zone',
        zone,
        edge,
        originClientX: e.clientX,
        originStart: zone.startMs,
        originEnd: zone.endMs,
        moved: false,
      };
      return;
    }

    // 节点本体由 NodeBlock 自己 stopPropagation，不会走到这里；
    // 但 ±EDGE_GRAB_PX 的扩展区会命中 node，此时不该开始平移（否则块边缘拖不动）。
    if (hit.kind === 'node') return;

    selectNode(null);
    selectEdge(null);
    selectZone(null);

    const el = scrollRef.current;
    dragRef.current = {
      kind: 'pan',
      originClientX: e.clientX,
      originScrollLeft: el?.scrollLeft ?? 0,
      moved: false,
    };

    // click-to-add：点空白即插入（需求：触摸设备兜底）
    if (clickToAdd && paletteActionId !== null && canEdit(lane)) {
      addNode(createNodeFromAction(program, registry, paletteActionId, lane, clampMs(p.x / pxPerMs)));
    }
  };

  const handleLaneDoubleClick = (lane: Lane, e: ReactMouseEvent<HTMLDivElement>): void => {
    if (!canEdit(lane)) return;
    const p = contentPoint(e.clientX, e.clientY);
    const hit = hitTest(layout, p);
    if (hit.kind === 'node' || hit.kind === 'zone') return;
    const actionId = paletteActionId ?? registry.actions[0]?.id;
    if (actionId === undefined) return;
    addNode(createNodeFromAction(program, registry, actionId, lane, clampMs(p.x / pxPerMs)));
  };

  // ---------------------------------------------------------------- 调色板拖入
  const handleDragOver = (lane: Lane, e: ReactDragEvent<HTMLDivElement>): void => {
    if (!canEdit(lane)) return;
    e.preventDefault();
    e.dataTransfer.dropEffect = 'copy';
    const p = contentPoint(e.clientX, e.clientY);
    const hit = hitTest(layout, p);
    setDropHint({ lane, ms: clampMs(p.x / pxPerMs) });
    void hit;
  };

  const handleDrop = (lane: Lane, e: ReactDragEvent<HTMLDivElement>): void => {
    setDropHint(null);
    if (!canEdit(lane)) return;
    e.preventDefault();
    const actionId = readActionIdFromDrop(e.dataTransfer);
    if (actionId === null) return;
    const p = contentPoint(e.clientX, e.clientY);
    addNode(createNodeFromAction(program, registry, actionId, lane, clampMs(p.x / pxPerMs)));
  };

  // ---------------------------------------------------------------- 缩放按钮
  const nudgeZoom = (factor: number): void => {
    setPxPerMs(Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, pxPerMs * factor)));
  };

  const fitAll = (): void => {
    const el = scrollRef.current;
    if (el === null) return;
    const w = Math.max(320, el.clientWidth - 20);
    setPxPerMs(Math.min(ZOOM_MAX, Math.max(ZOOM_MIN, w / AUTONOMOUS_DURATION_MS)));
    el.scrollLeft = 0;
  };

  // ---------------------------------------------------------------- 渲染
  const rootClass = `tl-root${className === undefined ? '' : ` ${className}`}`;

  return (
    <div className={rootClass}>
      {/* ============================================ 工具条 */}
      <div className="tl-tools">
        <button type="button" className="btn btn--sm btn--ghost" title="缩小 (Ctrl+滚轮)" onClick={() => nudgeZoom(1 / ZOOM_STEP)}>
          −
        </button>
        <span className="tl-zoom mono" title="缩放（px/ms）">
          {pxPerMs.toFixed(3)}
        </span>
        <button type="button" className="btn btn--sm btn--ghost" title="放大 (Ctrl+滚轮)" onClick={() => nudgeZoom(ZOOM_STEP)}>
          +
        </button>
        <button type="button" className="btn btn--sm btn--ghost" title="铺满 30s" onClick={fitAll}>
          适应
        </button>

        <span className="tl-tool-sep" />

        <button
          type="button"
          className={`btn btn--sm ${clickToAdd ? 'btn--primary' : 'btn--ghost'}`}
          title={clickToAdd ? '点选插入：已开启（点卡片 → 点泳道）' : '点选插入：关闭（用拖拽）'}
          onClick={() => {
            setClickToAdd(!clickToAdd);
          }}
        >
          点选插入
        </button>

        <span className="tl-tool-spacer" />

        <span className="tl-readout mono" title="播放头位置（拖竖线或标尺）">
          {fmtSec(playheadMs)}s
        </span>
        <span className="tl-tool-hint faint">Ctrl+滚轮缩放 · 空白拖动平移 · Delete 删除 · Ctrl+Z 撤销</span>
      </div>

      {/* ============================================ 泳道区 */}
      <div className="tl-body">
        {/* 泳道名（不随横向滚动） */}
        <div className="tl-gutter" style={{ paddingTop: RULER_HEIGHT }}>
          {layout.lanes.map((lane) => (
            <div
              key={lane.lane}
              className={`tl-gutter-cell tl-gutter-cell--${lane.lane}`}
              style={{ height: lane.h, marginBottom: layout.laneGap }}
              title={lane.hint}
            >
              <span className="tl-gutter-name">{lane.name}</span>
              <span className="tl-gutter-mode">{lane.lane === 'ally' ? '只读' : '可编辑'}</span>
            </div>
          ))}
        </div>

        {/* 时间轴内容 */}
        <div className="tl-scroll" ref={scrollRef}>
          <div className="tl-content" style={{ width: contentWidth }}>
            <div className="tl-ruler-wrap" style={{ height: RULER_HEIGHT }}>
              <Ruler
                pxPerMs={pxPerMs}
                width={contentWidth}
                onSeek={(ms) => {
                  setPlayhead(ms);
                }}
              />
            </div>

            <div
              className="tl-lanes"
              ref={lanesRef}
              style={{
                height: layout.height,
                // 100ms 网格步长（CSS 用 --grid-px 画 repeating-linear-gradient）
                ['--grid-px' as string]: `${Math.max(2, msToPx(SNAP_MS, pxPerMs))}px`,
              }}
            >
              {layout.lanes.map((lane) => (
                <div
                  key={lane.lane}
                  className={`tl-lane tl-lane--${lane.lane}${
                    dropHint !== null && dropHint.lane === lane.lane ? ' is-drop-target' : ''
                  }`}
                  style={{ top: lane.y, height: lane.h }}
                  onPointerDown={(e) => {
                    handleLaneDown(lane.lane, e);
                  }}
                  onDoubleClick={(e) => {
                    handleLaneDoubleClick(lane.lane, e);
                  }}
                  onDragOver={(e) => {
                    handleDragOver(lane.lane, e);
                  }}
                  onDragLeave={() => {
                    setDropHint(null);
                  }}
                  onDrop={(e) => {
                    handleDrop(lane.lane, e);
                  }}
                >
                  <div className="tl-lane-grid" aria-hidden="true" />

                  {/* ally 色块（可拖边缘 / 拖整体） */}
                  {lane.lane === 'ally'
                    ? lane.zones.map(({ zone, x, w }) => (
                        <div
                          key={zone.id}
                          className={`tl-zone${selectedZoneId === zone.id ? ' is-selected' : ''}`}
                          style={{ left: x, width: Math.max(6, w) }}
                          title={`${zone.name}\n${fmtMs(zone.startMs)} → ${fmtMs(zone.endMs)}\n拖边缘改时间窗（同时是防撞禁区）`}
                        >
                          <span className="tl-zone-name">{zone.name}</span>
                          <span className="tl-zone-span mono">
                            {fmtMs(zone.startMs)}–{fmtMs(zone.endMs)}
                          </span>
                          <span className="tl-zone-handle tl-zone-handle--left" aria-hidden="true" />
                          <span className="tl-zone-handle tl-zone-handle--right" aria-hidden="true" />
                        </div>
                      ))
                    : null}

                  {/* 节点块 */}
                  {lane.nodes.map((ln) => (
                    <NodeBlock
                      key={ln.node.id}
                      layout={ln}
                      spec={findSpec(registry, ln.node.action)}
                      selected={selectedNodeId === ln.node.id}
                      dragging={draggingId === ln.node.id}
                      playing={playingNodeId === ln.node.id}
                      hasError={errorNodeIds.has(ln.node.id)}
                      laneColorVar={LANE_COLOR[lane.lane]}
                      readOnly={!canEdit(lane.lane)}
                      onSelect={(node) => {
                        selectNode(node.id);
                      }}
                      onGrab={(mode, e) => {
                        const fromPort = (e.target as HTMLElement).classList.contains('tl-node-port');
                        handleGrab(ln.node.id, mode, e, fromPort);
                      }}
                    />
                  ))}

                  {/* 拖入落点提示 */}
                  {dropHint !== null && dropHint.lane === lane.lane ? (
                    <div className="tl-drop-hint" style={{ left: msToPx(dropHint.ms, pxPerMs) }}>
                      <span className="tl-drop-hint-label mono">{fmtMs(dropHint.ms)}</span>
                    </div>
                  ) : null}
                </div>
              ))}

              {/* 边 */}
              <EdgeLayer
                layout={layout}
                width={contentWidth}
                height={layout.height}
                selected={selectedEdge}
                hovered={hoveredEdge}
                pending={pending}
                onHover={setHoveredEdge}
                onSelect={(from, index) => {
                  selectEdge({ from, index });
                }}
                onDelete={(from, index) => {
                  deleteEdge(from, index);
                }}
              />

              {/* 播放头：向上跨过标尺，所以放在 lanes 内但 top 为负 */}
              <div className="tl-playhead-layer" style={{ top: -RULER_HEIGHT, height: RULER_HEIGHT + layout.height }}>
                <Playhead
                  ms={playheadMs}
                  pxPerMs={pxPerMs}
                  height={layout.height}
                  onSeek={(ms) => {
                    setPlayhead(ms, true);
                  }}
                  onScrubEnd={() => {
                    setPlayhead(playheadMs, false);
                  }}
                />
              </div>
            </div>
          </div>
        </div>
      </div>

      {/* ============================================ 预算条 */}
      <BudgetBar
        usedMs={usedMs}
        remainingMs={AUTONOMOUS_DURATION_MS - usedMs}
        robotNodeCount={program.nodes.filter((n) => n.lane === 'robot').length}
      />
    </div>
  );
}

/** 供其它组件复用的常量（保持时间轴口径唯一） */
export const TIMELINE_SNAP_MS = SNAP_MS;
export const TIMELINE_MIN_DUR_MS = MIN_DUR_MS;
export const TIMELINE_ZOOM = { min: ZOOM_MIN, max: ZOOM_MAX, step: ZOOM_STEP } as const;
export const TIMELINE_LANES = LANES;

/** 类型再导出，便于 Inspector 之类复用而不必知道 layout 细节 */
export type { TimelineLayout };
