/**
 * 泳道布局 —— 把 `AutoProgram` 转成纯几何数据，供时间轴组件直接渲染。
 *
 * 时间轴组件**不应该**自己算坐标：一切 px 换算都走本文件（`pxToMs` / `msToPx` 常量基准），
 * 这样拖拽、吸附、命中测试、标尺刻度共用一套数学。
 *
 * 约定：
 * - `x` 由 `startMs * pxPerMs` 得出；`w` 由 `durMs * pxPerMs` 得出。
 * - 坐标原点在时间轴内容区左上角（`x = 0` 对应 `ms = 0`）。
 * - `open` 时长的块右边界是虚线（`openTail: true`），宽度仍按 `durMs` 算。
 */

import {
  AUTONOMOUS_DURATION_MS,
  LANES,
  nodeEnd,
  type AllyZoneRecipe,
  type Lane,
  type ProgramNode,
} from './ir';

// ============================================================ 类型

/** 时间轴上绘制的一个节点块 */
export interface LaneNodeLayout {
  node: ProgramNode;
  /** 左边界（px） */
  x: number;
  /** 宽度（px） */
  w: number;
  /** 是否 `open` 时长（右边界虚线 + 斜纹） */
  openTail: boolean;
  /** 是否 `estimated` 时长（画「预算」角标） */
  estimated: boolean;
}

/** 一条泳道的布局 */
export interface LaneLayout {
  lane: Lane;
  /** 显示名 */
  name: string;
  /** 提示文本 */
  hint: string;
  /** 该泳道顶部的 y 坐标（px，相对时间轴内容区） */
  y: number;
  /** 泳道高度（px） */
  h: number;
  /** 机器人泳道可拖拽改变时长；其他泳道只读 */
  editable: boolean;
  nodes: LaneNodeLayout[];
  /** ally 泳道的色块（来自 allyZones） */
  zones: { zone: AllyZoneRecipe; x: number; w: number }[];
}

/** 布局结果的附加信息 */
export interface TimelineLayout {
  lanes: LaneLayout[];
  /** 内容区总宽（px）= `AUTONOMOUS_DURATION_MS * pxPerMs` */
  width: number;
  /** 内容区总高（px） */
  height: number;
  /** 每个泳道的高度 */
  laneHeight: number;
  /** 泳道间距 */
  laneGap: number;
  pxPerMs: number;
}

// ============================================================ 常量

/** 泳道高度（px） */
export const LANE_HEIGHT = 64;

/** 泳道之间的间距（px） */
export const LANE_GAP = 8;

/** 顶部标尺高度（px） */
export const RULER_HEIGHT = 28;

/** 默认时间轴缩放：30s 铺满 900px ≈ 0.03 px/ms */
export const DEFAULT_PX_PER_MS = 0.03;

/** 缩放范围 */
export const MIN_PX_PER_MS = 0.005;
export const MAX_PX_PER_MS = 0.4;

/** 节点最小可点击宽度（px），避免 0ms 节点拖不到 */
export const MIN_NODE_WIDTH_PX = 8;

/** 以 ms 为单位的吸附网格候选（拖拽时按缩放取合适的一档） */
export const SNAP_CANDIDATES_MS = [10, 25, 50, 100, 250, 500, 1000] as const;

// ============================================================ 换算

/** 毫秒 → 像素 */
export function msToPx(ms: number, pxPerMs: number): number {
  return ms * pxPerMs;
}

/** 像素 → 毫秒 */
export function pxToMs(px: number, pxPerMs: number): number {
  if (pxPerMs === 0) return 0;
  return px / pxPerMs;
}

/** 吸附到最近的网格（`gridMs` 为 0 时不吸附） */
export function snapMs(ms: number, gridMs: number): number {
  if (gridMs <= 0) return ms;
  return Math.round(ms / gridMs) * gridMs;
}

/** 按当前缩放选一个视觉上合适的吸附网格（约 8px 一格） */
export function autoSnapMs(pxPerMs: number): number {
  const targetPx = 8;
  for (const g of SNAP_CANDIDATES_MS) {
    if (g * pxPerMs >= targetPx) return g;
  }
  return SNAP_CANDIDATES_MS[SNAP_CANDIDATES_MS.length - 1];
}

/** 把时间值夹到 `[0, AUTONOMOUS_DURATION_MS]` */
export function clampMs(ms: number): number {
  if (!Number.isFinite(ms)) return 0;
  return Math.min(Math.max(ms, 0), AUTONOMOUS_DURATION_MS);
}

// ============================================================ 布局

/**
 * 计算整张时间轴的布局。
 *
 * @param program 程序
 * @param pxPerMs 缩放（px / ms）
 */
export function layoutLanes(
  program: { nodes: ProgramNode[]; allyZones: AllyZoneRecipe[] },
  pxPerMs: number,
): TimelineLayout {
  const safeScale = Number.isFinite(pxPerMs) && pxPerMs > 0 ? pxPerMs : DEFAULT_PX_PER_MS;

  const lanes: LaneLayout[] = LANES.map((def, i) => {
    const y = i * (LANE_HEIGHT + LANE_GAP);
    const nodes: LaneNodeLayout[] = program.nodes
      .filter((n) => n.lane === def.id)
      .sort((a, b) => a.t.start - b.t.start)
      .map((node) => {
        const w = Math.max(node.t.dur * safeScale, MIN_NODE_WIDTH_PX);
        return {
          node,
          x: node.t.start * safeScale,
          w,
          openTail: node.t.durKind === 'open',
          estimated: node.t.durKind === 'estimated',
        };
      });

    const zones =
      def.id === 'ally'
        ? program.allyZones.map((zone) => ({
            zone,
            x: zone.startMs * safeScale,
            w: Math.max((zone.endMs - zone.startMs) * safeScale, 1),
          }))
        : [];

    return {
      lane: def.id,
      name: def.name,
      hint: def.hint,
      y,
      h: LANE_HEIGHT,
      editable: def.id === 'robot',
      nodes,
      zones,
    };
  });

  const laneCount = LANES.length;
  return {
    lanes,
    width: AUTONOMOUS_DURATION_MS * safeScale,
    height: laneCount * LANE_HEIGHT + (laneCount - 1) * LANE_GAP,
    laneHeight: LANE_HEIGHT,
    laneGap: LANE_GAP,
    pxPerMs: safeScale,
  };
}

/** 取某条泳道的布局 */
export function laneOf(layout: TimelineLayout, lane: Lane): LaneLayout | undefined {
  return layout.lanes.find((l) => l.lane === lane);
}

// ============================================================ 命中测试

/** 命中测试的输入坐标（相对时间轴内容区） */
export interface HitPoint {
  x: number;
  y: number;
}

/** 命中测试结果 */
export type Hit =
  | { kind: 'node'; lane: Lane; nodeId: string; /** 命中左侧边缘（改 start） */ edge: 'left' | 'right' | 'body' }
  | { kind: 'zone'; allyZoneId: number }
  | { kind: 'lane'; lane: Lane }
  | { kind: 'empty' };

/** 边缘拖拽的容差（px） */
export const EDGE_GRAB_PX = 6;

/**
 * 命中测试：给定内容区坐标，返回命中项。
 * `layout` 由 `layoutLanes` 产出，因此 px 基准一致。
 *
 * **两遍策略**（关键：别让相邻节点的抓取区互相抢）：
 * 1. 先找**真正覆盖**该 x 的节点（`x ∈ [node.x, node.x + node.w]`），
 *    再按到左右边的距离决定 `left` / `right` / `body`。
 * 2. 没有节点覆盖时，才用 ±`EDGE_GRAB_PX` 的扩展区兜底（方便抓零宽/贴边的块）。
 *
 * 若只做第 2 步的单遍扩展匹配，`n1` 紧跟 `n2` 时 `n2` 的左抓取区会盖住 `n1` 的右边缘，
 * 导致 `n1` 无法被拖宽——这是必须避免的。
 */
export function hitTest(layout: TimelineLayout, point: HitPoint, topOffset = 0): Hit {
  const y = point.y - topOffset;

  const lane = layout.lanes.find((l) => y >= l.y && y < l.y + l.h);
  if (lane === undefined) return { kind: 'empty' };

  // ---- 第一遍：真正覆盖的点（后绘制的在上层，倒序查）
  for (let i = lane.nodes.length - 1; i >= 0; i -= 1) {
    const ln = lane.nodes[i];
    if (point.x < ln.x || point.x > ln.x + ln.w) continue;
    return { kind: 'node', lane: lane.lane, nodeId: ln.node.id, edge: edgeOf(ln, point.x) };
  }

  // ---- 第二遍：扩展抓取区兜底
  for (let i = lane.nodes.length - 1; i >= 0; i -= 1) {
    const ln = lane.nodes[i];
    if (point.x < ln.x - EDGE_GRAB_PX || point.x > ln.x + ln.w + EDGE_GRAB_PX) continue;
    return { kind: 'node', lane: lane.lane, nodeId: ln.node.id, edge: edgeOf(ln, point.x) };
  }

  // ally 色块
  if (lane.lane === 'ally') {
    for (const z of lane.zones) {
      if (point.x >= z.x && point.x <= z.x + z.w) {
        return { kind: 'zone', allyZoneId: z.zone.id };
      }
    }
  }

  return { kind: 'lane', lane: lane.lane };
}

/** 由 x 与块的相对位置判断拖拽模式（块很窄时退化成 body） */
function edgeOf(ln: LaneNodeLayout, x: number): 'left' | 'right' | 'body' {
  const grab = Math.min(EDGE_GRAB_PX, ln.w / 3);
  if (x <= ln.x + grab) return 'left';
  if (x >= ln.x + ln.w - grab) return 'right';
  return 'body';
}

/** 找与给定时刻重叠的节点（回放高亮用） */
export function nodesAt(layout: TimelineLayout, ms: number, lane?: Lane): ProgramNode[] {
  const out: ProgramNode[] = [];
  for (const l of layout.lanes) {
    if (lane !== undefined && l.lane !== lane) continue;
    for (const ln of l.nodes) {
      if (ms >= ln.node.t.start && ms < nodeEnd(ln.node)) out.push(ln.node);
    }
  }
  return out;
}

/** 找时间轴上当前时刻所属的机器人节点（回放定位用；边界取左闭右开） */
export function activeNodeAt(program: { nodes: ProgramNode[] }, ms: number): ProgramNode | undefined {
  const candidates = program.nodes
    .filter((n) => n.lane === 'robot')
    .filter((n) => ms >= n.t.start && ms < nodeEnd(n))
    .sort((a, b) => b.t.start - a.t.start);
  return candidates[0];
}

/** 生成标尺刻度（秒） */
export function rulerTicks(pxPerMs: number): { ms: number; x: number; major: boolean }[] {
  const stepMs = autoSnapMs(pxPerMs);
  const ticks: { ms: number; x: number; major: boolean }[] = [];
  for (let ms = 0; ms <= AUTONOMOUS_DURATION_MS; ms += stepMs) {
    ticks.push({ ms, x: ms * pxPerMs, major: ms % 1000 === 0 });
  }
  return ticks;
}

/**
 * 给定拖拽增量，算新的 `{start, dur}`。
 * 拖 body 时整体平移；拖左右边缘分别改 start / dur（dur 不小于 0）。
 */
export function applyDrag(
  node: ProgramNode,
  mode: 'body' | 'left' | 'right',
  deltaMs: number,
  opts: { snapGridMs?: number; minDurMs?: number; maxMs?: number } = {},
): { start: number; dur: number } {
  const grid = opts.snapGridMs ?? 0;
  const minDur = opts.minDurMs ?? 0;
  const maxMs = opts.maxMs ?? AUTONOMOUS_DURATION_MS;

  const clampStart = (v: number): number => Math.min(Math.max(v, 0), maxMs);
  const clampDur = (v: number): number => Math.min(Math.max(v, minDur), maxMs);

  switch (mode) {
    case 'body': {
      const start = clampStart(snapMs(node.t.start + deltaMs, grid));
      return { start, dur: clampDur(node.t.dur) };
    }
    case 'left': {
      const rawStart = snapMs(node.t.start + deltaMs, grid);
      const start = clampStart(Math.min(rawStart, node.t.start + node.t.dur - minDur));
      const dur = clampDur(node.t.dur - (start - node.t.start));
      return { start, dur };
    }
    case 'right': {
      const dur = clampDur(snapMs(node.t.start + node.t.dur + deltaMs, grid) - node.t.start);
      return { start: node.t.start, dur };
    }
  }
}
