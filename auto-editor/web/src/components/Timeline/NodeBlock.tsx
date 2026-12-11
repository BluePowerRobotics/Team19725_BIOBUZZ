/**
 * 单个节点方块。
 *
 * 外观按 `durKind` 区分（CONTRACT §2.2）：
 * - `fixed` / `estimated`：实心圆角块，`estimated` 右上角带「预算」角标
 * - `open`：斜纹填充（`repeating-linear-gradient`）+ 右边界虚线
 *
 * 交互不在这里实现（拖拽的数学在 `model/timeline.applyDrag`，由 `Timeline.tsx` 统一管），
 * 本组件只负责把「用户抓住了哪个部位」告诉父组件：`onGrab('body'|'left'|'right')`。
 */

import type { ReactElement, PointerEvent as ReactPointerEvent } from 'react';
import type { LaneNodeLayout } from '../../model/timeline';
import { DUR_KIND_LABEL, type ProgramNode } from '../../model/ir';
import type { ActionSpec } from '../../model/spec';
import { fmtMs } from '../shared/format';
import { nodeLabel, paramSummary } from '../shared/program';

/** 拖拽部位 */
export type GrabMode = 'body' | 'left' | 'right';

export interface NodeBlockProps {
  layout: LaneNodeLayout;
  spec: ActionSpec | undefined;
  selected: boolean;
  /** 是否正在被拖动（画抬起阴影） */
  dragging: boolean;
  /** 是否为当前回放时刻所在的节点 */
  playing?: boolean;
  /** 校验有 error 时描红 */
  hasError?: boolean;
  /** 泳道色（CSS 变量名，如 `--lane-robot`） */
  laneColorVar: string;
  /** 只读泳道（ally）不响应拖拽 */
  readOnly: boolean;
  onGrab: (mode: GrabMode, e: ReactPointerEvent<HTMLElement>) => void;
  onSelect: (node: ProgramNode) => void;
}

/** 块内心显示的行数：宽度够才显示第二行参数摘要 */
const MIN_WIDTH_FOR_SUMMARY = 74;

export default function NodeBlock({
  layout,
  spec,
  selected,
  dragging,
  playing = false,
  hasError = false,
  laneColorVar,
  readOnly,
  onGrab,
  onSelect,
}: NodeBlockProps): ReactElement {
  const { node, x, w, openTail, estimated } = layout;
  const label = nodeLabel(node, spec);
  const summary = paramSummary(node, spec);
  const narrow = w < MIN_WIDTH_FOR_SUMMARY;

  const classes = ['tl-node'];
  if (openTail) classes.push('tl-node--open');
  if (estimated) classes.push('tl-node--estimated');
  if (selected) classes.push('is-selected');
  if (dragging) classes.push('is-dragging');
  if (playing) classes.push('is-playing');
  if (hasError) classes.push('has-error');
  if (node.disabled === true) classes.push('is-disabled');
  if (readOnly) classes.push('is-readonly');

  return (
    <div
      className={classes.join(' ')}
      style={{
        left: x,
        width: w,
        // 泳道色通过 CSS 变量注入，样式表里只用 var(--node-color)
        ['--node-color' as string]: `var(${laneColorVar})`,
      }}
      title={`${label}\n${node.id} · ${node.action}\n${fmtMs(node.t.start)} → ${fmtMs(node.t.start + node.t.dur)}（${
        DUR_KIND_LABEL[node.t.durKind]
      }）`}
      data-node-id={node.id}
      onPointerDown={(e) => {
        e.stopPropagation();
        onSelect(node);
        if (readOnly) return;
        // 左/右边缘各 6px 抓取区（与 model/timeline.EDGE_GRAB_PX 口径一致）
        const rect = e.currentTarget.getBoundingClientRect();
        const grab = Math.min(6, rect.width / 3);
        const dx = e.clientX - rect.left;
        const mode: GrabMode = dx <= grab ? 'left' : dx >= rect.width - grab ? 'right' : 'body';
        onGrab(mode, e);
      }}
      onDoubleClick={(e) => {
        e.stopPropagation();
      }}
    >
      {estimated ? (
        <span className="tl-node-badge" title={`预算时长 ${fmtMs(node.t.dur)}`}>
          预算
        </span>
      ) : null}

      <span className="tl-node-title">
        {narrow ? label.slice(0, 1) : label}
      </span>

      {!narrow ? (
        <span className="tl-node-sub mono">
          {summary !== '' ? summary : node.id}
        </span>
      ) : null}

      <span className="tl-node-dur mono">{fmtMs(node.t.dur)}</span>

      {!readOnly ? (
        <>
          <span className="tl-node-handle tl-node-handle--left" aria-hidden="true" />
          <span className="tl-node-handle tl-node-handle--right" aria-hidden="true" />
          {/* 出边拖拽锚点：从右上角拖出到另一个节点 */}
          <span
            className="tl-node-port"
            title="拖到另一个节点建立边"
            aria-hidden="true"
            onPointerDown={(e) => {
              e.stopPropagation();
              e.preventDefault();
              onGrab('right', e);
            }}
          />
        </>
      ) : null}
    </div>
  );
}
