/**
 * 边的 SVG 覆盖层。
 *
 * 三种边按 CONTRACT §1.1 的语义区分外观：
 * - `onDone`：细灰线 + 箭头（默认边，画成顺滑直线/贝塞尔）
 * - `timeout`：琥珀色虚线，中间标注 `5000ms`
 * - `gate`：紫色虚线，中间标注表达式文本
 *
 * 布局口径完全复用 `model/timeline` 的 `TimelineLayout`（起点在节点右边缘中点，
 * 终点在目标节点左边缘中点），所以拖拽后弧线自动跟随，不需要任何额外测量。
 *
 * 交互：悬停高亮、点击选中（由父组件转 `selectEdge`）、右键删除（`onDelete`）。
 */

import { useMemo, type ReactElement } from 'react';
import type { Edge, Lane, ProgramNode } from '../../model/ir';
import type { TimelineLayout } from '../../model/timeline';
import { truncate } from '../shared/format';

/** 节点在内容区的矩形（px） */
export interface NodeRect {
  x: number;
  y: number;
  w: number;
  h: number;
  lane: Lane;
}

export interface EdgeLayerProps {
  layout: TimelineLayout;
  /** 内容区总宽（px） */
  width: number;
  /** 内容区总高（px） */
  height: number;
  /** 当前选中的边（`from` + `index`） */
  selected: { from: string; index: number } | null;
  /** 悬停的边 */
  hovered: { from: string; index: number } | null;
  /** 拖拽新建边时的临时曲线终点（内容区坐标）；null = 没在拖 */
  pending: { from: string; x: number; y: number } | null;
  onHover: (edge: { from: string; index: number } | null) => void;
  onSelect: (from: string, index: number) => void;
  onDelete: (from: string, index: number) => void;
}

/** 边的颜色（CSS 变量） */
const EDGE_STROKE: Record<Edge['kind'], string> = {
  onDone: 'var(--edge-ondone)',
  timeout: 'var(--edge-timeout)',
  gate: 'var(--edge-gate)',
};

/** 每条边的垂直错位（px）：避免同一对节点之间的多条边完全重叠 */
const EDGE_OFFSET_STEP = 5;

/**
 * 由同一对 (from,to) 的多条边算出各自的垂直偏移。
 *
 * mock 程序里 n1→n2 同时有 `onDone` 和 `timeout`，若不错位两条线会叠成一条，
 * 用户根本看不出有两条边。
 */
function offsetFor(layout: TimelineLayout, from: string, index: number): number {
  const node = findNode(layout, from);
  if (node === undefined) return 0;
  const count = node.out.length;
  if (count <= 1) return 0;
  // 以 0 为中心对称分布：count=2 → -2.5, +2.5
  return (index - (count - 1) / 2) * EDGE_OFFSET_STEP;
}

/** 找节点矩形；找不到返回 `undefined`（悬空边由校验面板报错，这里安静跳过） */
export function nodeRectOf(layout: TimelineLayout, id: string): NodeRect | undefined {
  for (const lane of layout.lanes) {
    for (const ln of lane.nodes) {
      if (ln.node.id === id) {
        return { x: ln.x, y: lane.y, w: ln.w, h: lane.h, lane: lane.lane };
      }
    }
  }
  return undefined;
}

/** 贝塞尔路径：从 a 到 b，横向控制点使曲线在节点间隙里平滑 */
function curvePath(ax: number, ay: number, bx: number, by: number): string {
  const dx = Math.max(24, Math.abs(bx - ax) * 0.35);
  const mx1 = ax + dx;
  const mx2 = bx - dx;
  return `M ${ax} ${ay} C ${mx1} ${ay}, ${mx2} ${by}, ${bx} ${by}`;
}

/** 水平直连（目标在右侧且同一泳道附近时更好看） */
function straightPath(ax: number, ay: number, bx: number, by: number): string {
  return `M ${ax} ${ay} L ${bx} ${by}`;
}

/** 箭头标记 id（每种边一张，颜色随 CSS 变量） */
const MARKERS: { kind: Edge['kind']; id: string }[] = [
  { kind: 'onDone', id: 'arrow-ondone' },
  { kind: 'timeout', id: 'arrow-timeout' },
  { kind: 'gate', id: 'arrow-gate' },
];

export default function EdgeLayer({
  layout,
  width,
  height,
  selected,
  hovered,
  pending,
  onHover,
  onSelect,
  onDelete,
}: EdgeLayerProps): ReactElement {
  /** 把所有边摊平成一维列表，便于统一渲染 */
  const edges = useMemo(() => {
    const out: { from: ProgramNode; index: number; edge: Edge; to: ProgramNode }[] = [];
    for (const n of layout.lanes.flatMap((l) => l.nodes)) {
      n.node.out.forEach((edge, index) => {
        const to = findNode(layout, edge.to);
        if (to !== undefined) out.push({ from: n.node, index, edge, to });
      });
    }
    return out;
  }, [layout]);

  /** 临时曲线：从起点节点右上角拖出 */
  const pendingFrom = pending === null ? undefined : nodeRectOf(layout, pending.from);

  return (
    <svg
      className="tl-edges"
      width={width}
      height={height}
      style={{ position: 'absolute', left: 0, top: 0, pointerEvents: 'none', overflow: 'visible' }}
    >
      <defs>
        {MARKERS.map((m) => (
          <marker
            key={m.id}
            id={m.id}
            viewBox="0 0 8 8"
            refX={7}
            refY={4}
            markerWidth={7}
            markerHeight={7}
            orient="auto-start-reverse"
          >
            <path d="M 0 0 L 8 4 L 0 8 z" fill={EDGE_STROKE[m.kind]} />
          </marker>
        ))}
      </defs>

      {edges.map(({ from, index, edge, to }) => {
        const a = nodeRectOf(layout, from.id);
        const b = nodeRectOf(layout, to.id);
        if (a === undefined || b === undefined) return null;

        const off = offsetFor(layout, from.id, index);
        const ax = a.x + a.w;
        const ay = a.y + a.h / 2 + off;
        const bx = b.x;
        const by = b.y + b.h / 2 + off;

        // 目标在左侧时走弧线绕回，避免线穿过整条泳道
        const path = bx >= ax ? straightPath(ax, ay, bx, by) : curvePath(ax, ay, bx, by);

        const isSelected = selected !== null && selected.from === from.id && selected.index === index;
        const isHovered = hovered !== null && hovered.from === from.id && hovered.index === index;
        const emphasised = isSelected || isHovered;

        const dashed = edge.kind !== 'onDone';
        const label = edgeLabel(edge);

        return (
          <g key={`${from.id}-${index}`} className="tl-edge">
            {/* 加宽的透明命中区：细线本身只有 1.5px，不好点 */}
            <path
              d={path}
              fill="none"
              stroke="transparent"
              strokeWidth={12}
              style={{ pointerEvents: 'stroke', cursor: 'pointer' }}
              onPointerEnter={() => onHover({ from: from.id, index })}
              onPointerLeave={() => onHover(null)}
              onClick={(e) => {
                e.stopPropagation();
                onSelect(from.id, index);
              }}
              onContextMenu={(e) => {
                e.preventDefault();
                e.stopPropagation();
                onDelete(from.id, index);
              }}
            >
              <title>{`${from.id} → ${to.id} · ${edge.kind}${edge.ms !== undefined ? ` ${edge.ms}ms` : ''}${
                edge.guard !== undefined && edge.guard !== null ? ` ${edge.guard}` : ''
              }\n左键选中 · 右键删除`}</title>
            </path>

            <path
              d={path}
              fill="none"
              stroke={EDGE_STROKE[edge.kind]}
              strokeWidth={emphasised ? 2.6 : 1.5}
              strokeDasharray={dashed ? '5 4' : undefined}
              markerEnd={`url(#${markerOf(edge.kind)})`}
              opacity={emphasised ? 1 : 0.78}
              style={{ pointerEvents: 'none' }}
            />

            {label !== null ? (
              <EdgeLabel x={(ax + bx) / 2} y={(ay + by) / 2 + off} text={label} emphasised={emphasised} />
            ) : null}
          </g>
        );
      })}

      {pending !== null && pendingFrom !== undefined ? (
        <path
          d={curvePath(pendingFrom.x + pendingFrom.w, pendingFrom.y + 6, pending.x, pending.y)}
          fill="none"
          stroke="var(--primary-hi)"
          strokeWidth={2}
          strokeDasharray="6 4"
          style={{ pointerEvents: 'none' }}
        />
      ) : null}
    </svg>
  );
}

function markerOf(kind: Edge['kind']): string {
  return kind === 'timeout' ? 'arrow-timeout' : kind === 'gate' ? 'arrow-gate' : 'arrow-ondone';
}

/** 边的中间标注文本；`onDone` 不需要标注（默认语义） */
function edgeLabel(edge: Edge): string | null {
  if (edge.kind === 'timeout') {
    return edge.ms === undefined ? '超时? ms 缺失' : `${edge.ms}ms`;
  }
  if (edge.kind === 'gate') {
    if (edge.guard === undefined || edge.guard === null || edge.guard.trim() === '') return '条件（空）';
    return truncate(edge.guard, 22);
  }
  return edge.label !== undefined && edge.label !== '' ? truncate(edge.label, 18) : null;
}

function findNode(layout: TimelineLayout, id: string): ProgramNode | undefined {
  for (const lane of layout.lanes) {
    for (const ln of lane.nodes) {
      if (ln.node.id === id) return ln.node;
    }
  }
  return undefined;
}

/** 边上的小标签（带底色，避免压在线上看不清） */
function EdgeLabel({ x, y, text, emphasised }: { x: number; y: number; text: string; emphasised: boolean }): ReactElement {
  // 粗略估算文本宽度：中文按 11px、ASCII 按 6.4px
  let w = 0;
  for (const ch of text) {
    w += ch.charCodeAt(0) > 0x2e80 ? 10 : 6.4;
  }
  const padX = 6;
  const boxW = w + padX * 2;
  const boxH = 15;

  return (
    <g style={{ pointerEvents: 'none' }}>
      <rect
        x={x - boxW / 2}
        y={y - boxH / 2}
        width={boxW}
        height={boxH}
        rx={4}
        fill="var(--bg-deep)"
        opacity={emphasised ? 0.96 : 0.82}
        stroke="var(--border-soft)"
        strokeWidth={1}
      />
      <text
        x={x}
        y={y + 3.6}
        textAnchor="middle"
        fontSize={9}
        fontFamily="var(--font-mono)"
        fill={emphasised ? 'var(--text-bright)' : 'var(--text-dim)'}
      >
        {text}
      </text>
    </g>
  );
}
