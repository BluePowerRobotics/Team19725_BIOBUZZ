/**
 * 程序操作辅助（组件层共用）—— 不修改 `src/model/*` 与 `src/store/*` 的公共 API。
 *
 * 这里只做**纯函数**：新建节点、换 action 时重映射参数、判断泳道可编辑性。
 * 之所以不把这些塞进 `model/ir.ts`，是因为它们依赖 `Registry`（spec 层），
 * 而 `model/ir.ts` 刻意不依赖 spec，保持「IR 可被 Java 端独立消费」。
 */

import {
  AUTONOMOUS_DURATION_MS,
  nextNodeId,
  type AutoProgram,
  type Lane,
  type ProgramNode,
} from '../../model/ir';
import {
  defaultParams,
  findSpec,
  validateParamValue,
  type ActionSpec,
  type ParamValue,
  type Registry,
} from '../../model/spec';
import { clampMs, snapMs } from '../../model/timeline';

/** 该泳道是否允许编辑节点（`ally` 只读，它是推定数据 + 防撞禁区） */
export function laneIsEditable(lane: Lane): boolean {
  return lane !== 'ally';
}

/**
 * 由 action 造一个新节点：id 由 `nextNodeId` 保证不撞，
 * 时长取 ActionSpec 的 `duration.estimateMs`（`open` 也按预算宽度画，见 CONTRACT §2.2），
 * 参数取 `defaultParams` 的完整默认表。
 */
export function createNodeFromAction(
  program: AutoProgram,
  registry: Registry,
  actionId: string,
  lane: Lane,
  startMs: number,
): ProgramNode {
  const spec = findSpec(registry, actionId);
  const dur = spec === undefined ? 2000 : Math.max(0, Math.round(spec.duration.estimateMs));
  return {
    id: nextNodeId(program),
    lane,
    action: actionId,
    t: {
      start: snapMs(clampMs(startMs), 100),
      dur,
      durKind: spec?.duration.kind ?? 'estimated',
    },
    params: spec === undefined ? {} : defaultParams(spec),
    out: [],
  };
}

/**
 * 换 action 时重映射参数：**保留键名相同且能通过新 spec 校验的值**，其余回落到默认值。
 *
 * 用 `validateParamValue` 而不是「键名存在即保留」，是因为两个 action 里同名的
 * `target` 可能是 `enum` 与 `pose`，盲留会让 IR 带上非法值（落盘到 Java 端才炸）。
 */
export function remapParams(
  oldParams: Record<string, ParamValue>,
  spec: ActionSpec,
): Record<string, ParamValue> {
  const next = defaultParams(spec);
  for (const p of spec.params) {
    const cur = oldParams[p.key];
    if (cur === undefined) continue;
    if (validateParamValue(p, cur) === null) next[p.key] = cur;
  }
  return next;
}

/** 节点的显示名 */
export function nodeLabel(node: ProgramNode, spec: ActionSpec | undefined): string {
  if (node.title !== undefined && node.title !== '') return node.title;
  return spec?.name ?? node.action;
}

/** 节点参数摘要（时间轴上块内第二行） */
export function paramSummary(node: ProgramNode, spec: ActionSpec | undefined): string {
  if (spec === undefined) return '';
  const parts: string[] = [];
  for (const p of spec.params) {
    if (p.hidden === true) continue;
    if (parts.length >= 2) break;
    const v = node.params[p.key] ?? p.default;
    if (v === undefined) continue;
    const text = paramValueText(p.type, v);
    if (text === '') continue;
    parts.push(`${p.key}=${text.length > 12 ? `${text.slice(0, 11)}…` : text}`);
  }
  return parts.join(' · ');
}

/** 参数值的短文本（内部用，避免在 components 里再 import 一次 spec 的格式化函数） */
function paramValueText(type: string, v: ParamValue): string {
  if (typeof v === 'boolean') return v ? '✓' : '✗';
  if (typeof v === 'number') return String(v);
  if (typeof v === 'string') return v.startsWith('=') ? `ƒ${v.slice(1)}` : v;
  if (Array.isArray(v)) return `${v.length} 点`;
  if (typeof v === 'object' && v !== null) {
    const rec = v as unknown as Record<string, unknown>;
    if (type === 'pose') {
      return `${String(rec.x)}, ${String(rec.y)}`;
    }
  }
  return '';
}

/** 自动阶段上限（时间轴拖拽要用，集中从这里导出免得各组件重复 import） */
export const TIMELINE_MAX_MS = AUTONOMOUS_DURATION_MS;
