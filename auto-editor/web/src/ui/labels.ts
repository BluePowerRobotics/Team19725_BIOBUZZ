import type { ApplyMode, ParamType } from '../ir/types';

export const TYPE_LABELS: Record<ParamType, string> = {
  number: '小数',
  integer: '整数',
  boolean: '布尔',
  string: '文本',
  enum: '选项',
};

export const APPLY_LABELS: Record<ApplyMode, string> = {
  live: '立即生效',
  nextNode: '下一节点生效',
  restart: '重启运行生效',
};

export const APPLY_SHORT: Record<ApplyMode, string> = {
  live: 'live',
  nextNode: 'nextNode',
  restart: 'restart',
};

export function applyLabel(apply: string | undefined): string {
  return APPLY_LABELS[apply as ApplyMode] ?? apply ?? '?';
}

export function typeLabel(type: string | undefined): string {
  return TYPE_LABELS[type as ParamType] ?? type ?? '?';
}

export function paramBadgeText(apply: string | undefined): string {
  if (apply === 'live') return 'live · 立即';
  if (apply === 'nextNode') return 'nextNode · 下一节点';
  if (apply === 'restart') return 'restart · 重启';
  return apply ?? '';
}

export function describeParamRange(spec: {
  min?: number | null;
  max?: number | null;
  unit?: string | null;
  options?: string[] | null;
}): string {
  if (spec.options && spec.options.length > 0) return spec.options.join(' / ');
  const bits: string[] = [];
  if (spec.min != null) bits.push(`≥ ${spec.min}`);
  if (spec.max != null) bits.push(`≤ ${spec.max}`);
  if (spec.unit) bits.push(spec.unit);
  return bits.join(' · ');
}

export function describeDefault(value: unknown): string {
  if (typeof value === 'string') return value === '' ? '（空）' : value;
  if (typeof value === 'boolean') return value ? 'true' : 'false';
  return String(value);
}

export const EMPTY_EDGE_MESSAGE = '先用节点建立流程，再添加边（ON_DONE / ON_TIMEOUT / GATE）。';

export function formatMs(ms: number | null | undefined): string {
  if (ms == null || !Number.isFinite(ms)) return '—';
  return `${(ms / 1000).toFixed(ms % 1000 === 0 ? 0 : 2)} s`;
}
