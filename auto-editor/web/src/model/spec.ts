/**
 * ActionSpec / Registry —— CONTRACT §2 的 TS 投影。
 *
 * **前端不得硬编码 action 列表**：真实来源是机器人端 `AutoActionRegistry` 导出的 JSON。
 * 本文件只定义形状 + 参数值的字符串化/解析（`paramValueToString` / `parseParamValue`），
 * 供参数面板与 IR 落盘共用。`MockTransport` 里的 `MOCK_REGISTRY` 是"没有机器人时"的替身，
 * 形状与真机导出完全一致。
 */

import { validateExpr } from './expr';

// ============================================================ 值形状

/** 场地位姿（英寸 / 弧度）。与 CONTRACT §4.3 坐标系一致：原点场地中心，x 右 y 上，heading 逆时针为正 */
export interface PoseValue {
  x: number;
  y: number;
  heading: number;
}

/** 参数类型（CONTRACT §2.1 表格，一字不动） */
export type ParamType =
  | 'number'
  | 'bool'
  | 'enum'
  | 'pose'
  | 'poseList'
  | 'teamColor'
  | 'int'
  | 'expression';

/** 参数的具体值。`pose` / `poseList` 用对象；其余为原始值 */
export type ParamValue = number | boolean | string | PoseValue | PoseValue[];

/** 参数取值类型（用于 UI 控件选择） */
export type ParamControl =
  | { kind: 'number'; min?: number; max?: number; step?: number; unit?: string }
  | { kind: 'int'; min?: number; max?: number; unit?: string }
  | { kind: 'bool' }
  | { kind: 'enum'; options: EnumOption[] }
  | { kind: 'pose' }
  | { kind: 'poseList' }
  | { kind: 'teamColor' }
  | { kind: 'expression' }
  | { kind: 'text' };

/** enum 参数的候选项 */
export interface EnumOption {
  value: string;
  label: string;
}

/** 参数分组（Inspector 分区显示） */
export type ParamGroup = 'main' | 'timing' | 'motion' | 'path' | 'safety' | 'advanced';

// ============================================================ ParamSpec

/** 单个参数的元数据 */
export interface ParamSpec {
  /** 参数键，与 `ProgramNode.params` 的 key 一致 */
  key: string;
  label: string;
  type: ParamType;
  default?: ParamValue;
  /** enum 必填 */
  options?: EnumOption[];
  unit?: string;
  min?: number;
  max?: number;
  step?: number;
  group?: ParamGroup;
  /** 帮助文本（Inspector 显示在 ? 气泡里） */
  doc?: string;
  /** 是否允许写成 `=表达式`（默认 number/int/pose 允许） */
  allowExpr?: boolean;
  /** 隐藏（高级参数折叠） */
  hidden?: boolean;
}

// ============================================================ ActionSpec

/** 时长模型种类（CONTRACT §2.2） */
export type DurationKind = 'fixed' | 'estimated' | 'open';

/** 时长模型 */
export interface DurationModel {
  kind: DurationKind;
  estimateMs: number;
  /** 仅 `open` 有意义：条件驱动的超时上限 */
  timeoutMs?: number;
}

/** 动作分类 */
export interface ActionCategory {
  id: string;
  name: string;
  color: string;
}

/** 单个 action 的元数据（= 调色板里一个可拖拽项） */
export interface ActionSpec {
  /** 全局唯一 id，如 `shoot.autoAim` */
  id: string;
  name: string;
  category: string;
  /** Java 实现类全名（调试用） */
  impl?: string;
  doc?: string;
  duration: DurationModel;
  params: ParamSpec[];
  /** 本 action 会读取的信号名（白名单见 CONTRACT §4.1） */
  signals?: string[];
  /** 读的物理量 */
  reads?: string[];
  /** 写的物理量 */
  writes?: string[];
}

/** 注册表（机器人端导出的 JSON，CONTRACT §2） */
export interface Registry {
  version: number;
  generatedAt: string;
  categories: ActionCategory[];
  actions: ActionSpec[];
}

// ============================================================ 查找

/** 按 id 找 action；找不到返回 `undefined`（不抛错，UI 容错） */
export function findSpec(registry: Registry, id: string): ActionSpec | undefined {
  return registry.actions.find((a) => a.id === id);
}

/** 按 id 找 category */
export function findCategory(registry: Registry, id: string): ActionCategory | undefined {
  return registry.categories.find((c) => c.id === id);
}

/** 取某分类的颜色，缺省用主色 */
export function categoryColor(registry: Registry, categoryId: string): string {
  return findCategory(registry, categoryId)?.color ?? '#3b82f6';
}

/** 按分类分组（调色板渲染用） */
export function groupByCategory(
  registry: Registry,
): { category: ActionCategory; actions: ActionSpec[] }[] {
  return registry.categories.map((category) => ({
    category,
    actions: registry.actions.filter((a) => a.category === category.id),
  }));
}

// ============================================================ 参数值判定

/** 是否为 `=表达式` 字符串（CONTRACT §2.1「参数关联」） */
export function isExprRef(v: unknown): v is string {
  return typeof v === 'string' && v.trimStart().startsWith('=');
}

/** 取表达式体（去掉前导 `=`） */
export function exprRefBody(v: string): string {
  const i = v.indexOf('=');
  return i < 0 ? v : v.slice(i + 1);
}

/** 该参数类型是否允许写成表达式 */
export function paramAllowsExpr(spec: ParamSpec): boolean {
  if (spec.allowExpr !== undefined) return spec.allowExpr;
  return spec.type === 'number' || spec.type === 'int' || spec.type === 'expression';
}

/** 参数默认值（缺省按类型推断） */
export function defaultParamValue(spec: ParamSpec): ParamValue {
  if (spec.default !== undefined) return spec.default;
  switch (spec.type) {
    case 'number':
    case 'int':
      return 0;
    case 'bool':
      return false;
    case 'enum':
      return spec.options?.[0]?.value ?? '';
    case 'pose':
      return { x: 0, y: 0, heading: 0 };
    case 'poseList':
      return [];
    case 'teamColor':
      return 'RED';
    case 'expression':
      return '';
  }
}

/** 由 ActionSpec 建一份完整默认参数表 */
export function defaultParams(spec: ActionSpec): Record<string, ParamValue> {
  const out: Record<string, ParamValue> = {};
  for (const p of spec.params) {
    out[p.key] = defaultParamValue(p);
  }
  return out;
}

/** 参数面板用：把 ParamSpec 映射成控件描述 */
export function controlFor(spec: ParamSpec): ParamControl {
  switch (spec.type) {
    case 'number':
      return { kind: 'number', min: spec.min, max: spec.max, step: spec.step, unit: spec.unit };
    case 'int':
      return { kind: 'int', min: spec.min, max: spec.max, unit: spec.unit };
    case 'bool':
      return { kind: 'bool' };
    case 'enum':
      return { kind: 'enum', options: spec.options ?? [] };
    case 'pose':
      return { kind: 'pose' };
    case 'poseList':
      return { kind: 'poseList' };
    case 'teamColor':
      return { kind: 'teamColor' };
    case 'expression':
      return { kind: 'expression' };
  }
}

// ============================================================ 值 ↔ 字符串

function fmtNumber(v: number): string {
  if (!Number.isFinite(v)) return String(v);
  if (Number.isInteger(v)) return String(v);
  // 去掉浮点噪声尾巴，最多 6 位小数
  return String(Number(v.toFixed(6)));
}

/**
 * 参数值 → 字符串（落盘 / 输入框 / 表格显示共用一个口径）。
 * - `pose` → `x, y, heading`
 * - `poseList` → `;` 分隔的 pose 串
 * - 其余 → 简单字符串化
 */
export function paramValueToString(type: ParamType, v: ParamValue | undefined): string {
  if (v === undefined || v === null) return '';
  switch (type) {
    case 'number':
    case 'int':
      return typeof v === 'number' && Number.isFinite(v) ? fmtNumber(v) : String(v);
    case 'bool':
      return v === true ? 'true' : 'false';
    case 'enum':
    case 'teamColor':
    case 'expression':
      return String(v);
    case 'pose': {
      const p = asPose(v);
      return p === null ? String(v) : `${fmtNumber(p.x)}, ${fmtNumber(p.y)}, ${fmtNumber(p.heading)}`;
    }
    case 'poseList': {
      if (!Array.isArray(v)) return '';
      return v
        .map((item) => {
          const p = asPose(item);
          return p === null ? '' : `${fmtNumber(p.x)}, ${fmtNumber(p.y)}, ${fmtNumber(p.heading)}`;
        })
        .filter((s) => s !== '')
        .join('; ');
    }
  }
}

/**
 * 字符串 → 参数值。宽松解析：解析失败时退回默认值，**不抛错**
 * （UI 一路输入 `1.` 这种中间态时不能崩）。
 * - `number`：支持 `=表达式` 原样保存（返回字符串，由求值层处理）
 */
export function parseParamValue(
  type: ParamType,
  src: string,
): { ok: true; value: ParamValue } | { ok: false; error: string } {
  const text = src.trim();

  if (text.startsWith('=')) {
    if (type === 'number' || type === 'int' || type === 'pose' || type === 'expression') {
      const err = validateExpr(text.slice(1));
      if (err !== null) return { ok: false, error: err };
      return { ok: true, value: text };
    }
    return { ok: false, error: `参数类型 ${type} 不支持表达式` };
  }

  switch (type) {
    case 'number': {
      if (text === '') return { ok: false, error: '数值不能为空' };
      const n = Number(text);
      if (!Number.isFinite(n)) return { ok: false, error: `"${text}" 不是合法数值` };
      return { ok: true, value: n };
    }
    case 'int': {
      if (text === '') return { ok: false, error: '整数不能为空' };
      const n = Number(text);
      if (!Number.isFinite(n) || !Number.isInteger(n)) {
        return { ok: false, error: `"${text}" 不是合法整数` };
      }
      return { ok: true, value: n };
    }
    case 'bool': {
      const t = text.toLowerCase();
      if (t === 'true' || t === '1') return { ok: true, value: true };
      if (t === 'false' || t === '0' || t === '') return { ok: true, value: false };
      return { ok: false, error: `"${text}" 不是合法布尔值` };
    }
    case 'enum':
    case 'teamColor':
    case 'expression':
      return { ok: true, value: text };
    case 'pose': {
      const p = parsePose(text);
      return p === null ? { ok: false, error: '位姿格式应为 "x, y, heading"' } : { ok: true, value: p };
    }
    case 'poseList': {
      const parts = text
        .split(/[;\n]/)
        .map((s) => s.trim())
        .filter((s) => s !== '');
      const list: PoseValue[] = [];
      for (const part of parts) {
        const p = parsePose(part);
        if (p === null) return { ok: false, error: `无法解析位姿 "${part}"` };
        list.push(p);
      }
      return { ok: true, value: list };
    }
  }
}

/** 解析 `x, y, heading`（分隔符接受逗号 / 空白）；失败返回 `null` */
export function parsePose(src: string): PoseValue | null {
  const nums = src
    .split(/[,;\s]+/)
    .map((s) => s.trim())
    .filter((s) => s !== '')
    .map(Number);
  if (nums.length !== 3 || nums.some((n) => !Number.isFinite(n))) return null;
  return { x: nums[0], y: nums[1], heading: nums[2] };
}

/**
 * 收窄为 `PoseValue`。Gson 宽松进来的 `unknown`（含缺 heading 的对象）都走这里。
 * 非法返回 `null`。
 */
export function asPose(v: unknown): PoseValue | null {
  if (typeof v !== 'object' || v === null) return null;
  const rec = v as Record<string, unknown>;
  const x = rec.x;
  const y = rec.y;
  const h = rec.heading ?? rec.headingRad ?? 0;
  if (typeof x !== 'number' || typeof y !== 'number' || typeof h !== 'number') return null;
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(h)) return null;
  return { x, y, heading: h };
}

/** 校验单个参数值是否与 spec 相容；返回错误信息或 `null` */
export function validateParamValue(spec: ParamSpec, v: ParamValue | undefined): string | null {
  if (v === undefined) return spec.default === undefined ? null : null;
  if (typeof v === 'string' && isExprRef(v)) {
    if (!paramAllowsExpr(spec)) return `参数 ${spec.key} 不支持表达式`;
    return validateExpr(exprRefBody(v));
  }
  switch (spec.type) {
    case 'number':
    case 'int':
      if (typeof v !== 'number' || !Number.isFinite(v)) return `参数 ${spec.key} 应为数值`;
      if (spec.type === 'int' && !Number.isInteger(v)) return `参数 ${spec.key} 应为整数`;
      if (spec.min !== undefined && v < spec.min) return `参数 ${spec.key} 小于下限 ${spec.min}`;
      if (spec.max !== undefined && v > spec.max) return `参数 ${spec.key} 大于上限 ${spec.max}`;
      return null;
    case 'bool':
      return typeof v === 'boolean' ? null : `参数 ${spec.key} 应为布尔值`;
    case 'enum':
      if (typeof v !== 'string') return `参数 ${spec.key} 应为字符串`;
      return (spec.options ?? []).some((o) => o.value === v)
        ? null
        : `参数 ${spec.key} 的取值 "${v}" 不在候选项内`;
    case 'teamColor':
      return typeof v === 'string' ? null : `参数 ${spec.key} 应为队伍颜色字符串`;
    case 'pose':
      return asPose(v) === null ? `参数 ${spec.key} 应为位姿` : null;
    case 'poseList':
      return Array.isArray(v) ? null : `参数 ${spec.key} 应为位姿数组`;
    case 'expression':
      return typeof v === 'string' ? validateExpr(v) : `参数 ${spec.key} 应为表达式字符串`;
  }
}
