/**
 * AutoProgram IR —— CONTRACT §1 的完整 TS 类型 + 纯工具函数。
 *
 * 这是**所有人依赖的地基**：机器人端（Java/Gson）与前端（TS）共用同一份形状。
 * 本文件不 import 任何 React / DOM 代码，可被任意层安全引用。
 *
 * 落盘口径：`getSettingsFile("auto_program.json")`，UTF-8 JSON，字段名与 CONTRACT 完全一致。
 */

import type { ParamValue } from './spec';

// ============================================================ 枚举 / 基本类型

/** 队伍颜色 */
export type TeamColor = 'RED' | 'BLUE';

/** 泳道：`robot` 可执行；`path` 只提供意图参数；`ally` 只读展示（且是防撞禁区） */
export type Lane = 'robot' | 'path' | 'ally';

/** 边的种类（CONTRACT §1.1「边语义」，OR 语义） */
export type EdgeKind = 'onDone' | 'timeout' | 'gate';

/** 时长种类（CONTRACT §2.2）：fixed 固定 / estimated 预算 / open 条件驱动 */
export type DurKind = 'fixed' | 'estimated' | 'open';

/** 场地坐标点（英寸） */
export interface Point2 {
  x: number;
  y: number;
}

/** 一条边：从节点出，指向 `to` */
export interface Edge {
  /** 目标节点 id */
  to: string;
  kind: EdgeKind;
  /** 仅 `timeout` 有意义：投递后满多少毫秒触发 */
  ms?: number;
  /** 仅 `gate` 有意义：表达式源码（CONTRACT §1.2 文法）；为 null 表示恒假（停用） */
  guard?: string | null;
  /** UI 可选标注 */
  label?: string;
}

/** 节点时间（名义时刻，毫秒，相对自动阶段 START） */
export interface NodeTiming {
  /** 起始毫秒 */
  start: number;
  /** 名义时长毫秒 */
  dur: number;
  /** 时长种类 */
  durKind: DurKind;
}

/** 状态机节点 = 一个 action 的一次投递 */
export interface ProgramNode {
  /** 唯一 id，如 `n1` */
  id: string;
  lane: Lane;
  /** ActionSpec.id（调色板里的那个 id） */
  action: string;
  /** 名义时刻 */
  t: NodeTiming;
  /** 按 ActionSpec.params 解析；值可为字面量或以 `=` 开头的表达式字符串 */
  params: Record<string, ParamValue>;
  /** 出边；无出边 = 终止节点 */
  out: Edge[];
  /** UI 显示名（缺省用 ActionSpec.name） */
  title?: string;
  /** 备注 */
  note?: string;
  /** 折叠/禁用 */
  disabled?: boolean;
}

/** 队友泳道数据 = 防撞禁区（一份数据两处用，CONTRACT §5） */
export interface AllyZoneRecipe {
  /** 顺序号 1..5（对应 AutoParams.ALLY_ZONE_1..5） */
  id: number;
  name: string;
  /** 相对自动阶段 START 的毫秒数 */
  startMs: number;
  /** 含端点 */
  endMs: number;
  /** 红队视角多边形（矩形也可），蓝队自动中心对称 */
  poly: [number, number][];
  color: string;
}

/** OpMode 的 public static 全局量投影 */
export type Globals = Record<string, number | boolean | string>;

/** 兼容别名（任务书里出现过 `Gloabls` 的笔误，保留以免下游 import 报错） */
export type Gloabls = Globals;

/** 自动程序 IR（运行时真相源） */
export interface AutoProgram {
  version: number;
  name: string;
  teamColor: TeamColor;
  notes: string;
  globals: Globals;
  nodes: ProgramNode[];
  allyZones: AllyZoneRecipe[];
}

// ============================================================ 常量

/** 自动阶段总时长，对应 `HypParams.AUTONOMOUS_DURATION_MS = 30000` */
export const AUTONOMOUS_DURATION_MS = 30000;

/** 停车兜底阈值，对应 `HypParams.PARK_TIME_THRESHOLD_MS = 3000` */
export const PARK_TIME_THRESHOLD_MS = 3000;

/** 当前 IR 版本 */
export const IR_VERSION = 1;

/** 红队起始位姿，对应 `HypParams.startPoseRed = (72 - 8.81968504, -12, π)` */
export const START_POSE_RED = { x: 72 - 8.81968504, y: -12, heading: Math.PI } as const;

/** 蓝队起始位姿（中心对称） */
export const START_POSE_BLUE = { x: -(72 - 8.81968504), y: 12, heading: 0 } as const;

/** 泳道渲染顺序（上 → 下）与显示名 */
export const LANES: { id: Lane; name: string; hint: string }[] = [
  { id: 'robot', name: '机器人', hint: '可执行泳道' },
  { id: 'path', name: '路径', hint: '意图参数（不独立执行）' },
  { id: 'ally', name: '队友（推定）', hint: '只读 · 同时是防撞禁区' },
];

/** 边的显示名 */
export const EDGE_KIND_LABEL: Record<EdgeKind, string> = {
  onDone: '完成',
  timeout: '超时',
  gate: '条件',
};

/** 时长的显示名 */
export const DUR_KIND_LABEL: Record<DurKind, string> = {
  fixed: '固定',
  estimated: '预算',
  open: '条件驱动',
};

// ============================================================ 默认值工厂

let nodeSeq = 0;

/** 生成一个新的、当前程序内不冲突的节点 id（`n1`、`n2`…） */
export function nextNodeId(program: AutoProgram): string {
  let max = 0;
  for (const n of program.nodes) {
    const m = /^n(\d+)$/.exec(n.id);
    if (m !== null) {
      const v = Number(m[1]);
      if (Number.isFinite(v) && v > max) max = v;
    }
  }
  // 防同一帧内多次调用拿到同一个 id（程序还没被 reducer 更新时）
  nodeSeq = Math.max(nodeSeq, max);
  nodeSeq += 1;
  return `n${nodeSeq}`;
}

/** 节点工厂：给一份最小可用的新节点 */
export function newNode(
  action: string,
  overrides: Partial<ProgramNode> & { id?: string } = {},
): ProgramNode {
  const id = overrides.id ?? 'n1';
  return {
    id,
    lane: overrides.lane ?? 'robot',
    action,
    t: overrides.t ?? { start: 0, dur: 2500, durKind: 'fixed' },
    params: overrides.params ?? {},
    out: overrides.out ?? [],
    ...(overrides.title !== undefined ? { title: overrides.title } : {}),
    ...(overrides.note !== undefined ? { note: overrides.note } : {}),
    ...(overrides.disabled !== undefined ? { disabled: overrides.disabled } : {}),
  };
}

/** 空的盟友区配方 */
export function newAllyZone(id: number): AllyZoneRecipe {
  const start = Math.max(0, (id - 1) * 4000);
  return {
    id,
    name: `ally${id}`,
    startMs: start,
    endMs: Math.min(AUTONOMOUS_DURATION_MS, start + 6000),
    poly: [
      [-24, -25],
      [24, -25],
      [24, -1],
      [-24, -1],
    ],
    color: '#f59e0b',
  };
}

/** 空程序（新程序默认值） */
export function emptyProgram(name = 'Untitled', teamColor: TeamColor = 'RED'): AutoProgram {
  return {
    version: IR_VERSION,
    name,
    teamColor,
    notes: '',
    globals: {},
    nodes: [],
    allyZones: [],
  };
}

// ============================================================ 查找 / 遍历

/** 按 id 找节点 */
export function nodeById(program: AutoProgram, id: string): ProgramNode | undefined {
  return program.nodes.find((n) => n.id === id);
}

/** 按 id 找节点的下标（找不到 -1） */
export function nodeIndex(program: AutoProgram, id: string): number {
  return program.nodes.findIndex((n) => n.id === id);
}

/** 取某泳道的节点（按 start 升序） */
export function nodesInLane(program: AutoProgram, lane: Lane): ProgramNode[] {
  return program.nodes.filter((n) => n.lane === lane).sort((a, b) => a.t.start - b.t.start);
}

/** 所有入边（含来源信息） */
export function incomingEdges(program: AutoProgram, id: string): { from: ProgramNode; edge: Edge }[] {
  const out: { from: ProgramNode; edge: Edge }[] = [];
  for (const from of program.nodes) {
    for (const edge of from.out) {
      if (edge.to === id) out.push({ from, edge });
    }
  }
  return out;
}

/** 起始节点：没有被任何边指向的节点里 start 最小的；全被指向则取 start 最小的 */
export function entryNode(program: AutoProgram): ProgramNode | undefined {
  if (program.nodes.length === 0) return undefined;
  const pointed = new Set<string>();
  for (const n of program.nodes) for (const e of n.out) pointed.add(e.to);
  const roots = program.nodes.filter((n) => !pointed.has(n.id));
  const pool = roots.length > 0 ? roots : program.nodes;
  return [...pool].sort((a, b) => a.t.start - b.t.start)[0];
}

/**
 * 拓扑序（按 `t.start` 升序的稳定排序）。
 *
 * 说明：IR 允许 `gate` 边回环（`n1 → … → n1`），是**有环图**，严格拓扑排序不成立。
 * 因此本函数按「起始时刻」稳定排序 —— 这恰好是时间轴渲染所需的顺序，
 * 与 CONTRACT §1.1「未显式指派时按 start 顺序串」的口径一致。
 */
export function topoOrder(program: AutoProgram): ProgramNode[] {
  return [...program.nodes].sort((a, b) => {
    if (a.t.start !== b.t.start) return a.t.start - b.t.start;
    return a.id.localeCompare(b.id, 'en', { numeric: true });
  });
}

// ============================================================ 时长 / 预算

/** 单节点名义结束时刻 */
export function nodeEnd(node: ProgramNode): number {
  return node.t.start + node.t.dur;
}

/** 程序名义总时长（= 所有节点里最终结束时刻；空程序为 0） */
export function programDuration(program: AutoProgram): number {
  let max = 0;
  for (const n of program.nodes) {
    const end = nodeEnd(n);
    if (end > max) max = end;
  }
  return max;
}

/** 机器人泳道的名义累计时长（单条链求和口径，不是取最大值） */
export function robotLaneNominalMs(program: AutoProgram): number {
  return program.nodes
    .filter((n) => n.lane === 'robot')
    .reduce((sum, n) => sum + n.t.dur, 0);
}

/** 余量：`AUTONOMOUS_DURATION_MS - 机器人泳道名义累计`（可负 = 超时） */
export function budgetRemainingMs(program: AutoProgram): number {
  return AUTONOMOUS_DURATION_MS - robotLaneNominalMs(program);
}

/** 是否超时 */
export function isOverBudget(program: AutoProgram): boolean {
  return budgetRemainingMs(program) < 0;
}

// ============================================================ 校验

/** 校验问题级别 */
export type IssueLevel = 'error' | 'warning';

/** 一条校验问题 */
export interface Issue {
  level: IssueLevel;
  /** 出问题的节点 id（程序级问题可缺省） */
  nodeId?: string;
  /** 出问题的边下标 */
  edgeIndex?: number;
  /** 问题代码，便于 UI 分类图标 */
  code: string;
  message: string;
}

/**
 * 校验程序。
 *
 * 检查项：
 * - `version` 不是 1；程序名空
 * - 节点 id 重复 / 缺失
 * - 节点引用了未注册的 action（注册表可选，传了就查）
 * - `dur` 为负、`start` 为负
 * - 边的 `to` 指向不存在的节点（error）、指向自己（warning）
 * - `timeout` 边缺 `ms`（error）、`ms <= 0`（warning）
 * - `gate` 边缺 `guard`（warning，视为停用）
 * - 没有任何出边的节点不在机器人泳道（warning：非终止泳道静默终止）
 * - 名义累计超 30s（error）
 * - 无节点（warning）
 * - 盟友区时间窗倒置 / 越界（warning）
 */
export function validateProgram(
  program: AutoProgram,
  registry?: { actions: { id: string }[] },
): Issue[] {
  const issues: Issue[] = [];
  const push = (i: Issue): void => {
    issues.push(i);
  };

  if (program.version !== IR_VERSION) {
    push({
      level: 'warning',
      code: 'version',
      message: `IR 版本为 ${program.version}，当前前端支持 ${IR_VERSION}`,
    });
  }
  if (program.name.trim() === '') {
    push({ level: 'error', code: 'name-empty', message: '程序名为空' });
  }

  if (program.nodes.length === 0) {
    push({ level: 'warning', code: 'no-nodes', message: '程序里没有任何节点' });
  }

  const known = registry === undefined ? undefined : new Set(registry.actions.map((a) => a.id));
  const ids = new Set<string>();

  for (const n of program.nodes) {
    if (n.id.trim() === '') {
      push({ level: 'error', code: 'node-id-empty', message: '存在没有 id 的节点' });
    } else if (ids.has(n.id)) {
      push({ level: 'error', nodeId: n.id, code: 'node-id-dup', message: `节点 id "${n.id}" 重复` });
    } else {
      ids.add(n.id);
    }

    if (known !== undefined && !known.has(n.action)) {
      push({
        level: 'error',
        nodeId: n.id,
        code: 'action-unknown',
        message: `节点 ${n.id} 引用了未注册的 action "${n.action}"`,
      });
    }

    if (n.t.dur < 0) {
      push({
        level: 'error',
        nodeId: n.id,
        code: 'dur-negative',
        message: `节点 ${n.id} 的时长为负（${n.t.dur} ms）`,
      });
    }
    if (n.t.start < 0) {
      push({
        level: 'warning',
        nodeId: n.id,
        code: 'start-negative',
        message: `节点 ${n.id} 的起始时刻为负（${n.t.start} ms）`,
      });
    }
    if (n.lane === 'ally') {
      push({
        level: 'warning',
        nodeId: n.id,
        code: 'lane-ally',
        message: `节点 ${n.id} 位于 ally 泳道，不会被执行`,
      });
    }
  }

  // 边
  for (const n of program.nodes) {
    n.out.forEach((e, i) => {
      if (!ids.has(e.to)) {
        push({
          level: 'error',
          nodeId: n.id,
          edgeIndex: i,
          code: 'edge-dangling',
          message: `节点 ${n.id} 的第 ${i + 1} 条边指向不存在的节点 "${e.to}"`,
        });
      }
      if (e.to === n.id) {
        push({
          level: 'warning',
          nodeId: n.id,
          edgeIndex: i,
          code: 'edge-self',
          message: `节点 ${n.id} 的第 ${i + 1} 条边指向自身`,
        });
      }
      if (e.kind === 'timeout') {
        if (e.ms === undefined) {
          push({
            level: 'error',
            nodeId: n.id,
            edgeIndex: i,
            code: 'edge-timeout-ms',
            message: `节点 ${n.id} 的超时边缺少 ms`,
          });
        } else if (e.ms <= 0) {
          push({
            level: 'warning',
            nodeId: n.id,
            edgeIndex: i,
            code: 'edge-timeout-ms',
            message: `节点 ${n.id} 的超时边 ms 应大于 0（当前 ${e.ms}）`,
          });
        }
      }
      if (e.kind === 'gate' && (e.guard === undefined || e.guard === null || e.guard.trim() === '')) {
        push({
          level: 'warning',
          nodeId: n.id,
          edgeIndex: i,
          code: 'edge-gate-empty',
          message: `节点 ${n.id} 的条件边没有 guard，将永不触发`,
        });
      }
    });

    if (n.out.length === 0 && n.lane === 'robot' && program.nodes.length > 1) {
      push({
        level: 'warning',
        nodeId: n.id,
        code: 'node-terminal',
        message: `节点 ${n.id} 没有出边，程序在此终止`,
      });
    }
  }

  // 预算
  const nominal = robotLaneNominalMs(program);
  if (nominal > AUTONOMOUS_DURATION_MS) {
    push({
      level: 'error',
      code: 'over-budget',
      message: `机器人泳道名义累计 ${nominal} ms 超过自动阶段 ${AUTONOMOUS_DURATION_MS} ms`,
    });
  } else if (nominal > AUTONOMOUS_DURATION_MS - PARK_TIME_THRESHOLD_MS) {
    push({
      level: 'warning',
      code: 'near-budget',
      message: `名义累计 ${nominal} ms 距上限不足停车阈值 ${PARK_TIME_THRESHOLD_MS} ms`,
    });
  }

  // 盟友区
  program.allyZones.forEach((z, i) => {
    if (z.endMs <= z.startMs) {
      push({
        level: 'warning',
        code: 'zone-window',
        message: `盟友区 ${z.name}（#${i + 1}）时间窗倒置或为空`,
      });
    }
    if (z.startMs < 0 || z.endMs > AUTONOMOUS_DURATION_MS) {
      push({
        level: 'warning',
        code: 'zone-range',
        message: `盟友区 ${z.name}（#${i + 1}）时间窗超出 0..${AUTONOMOUS_DURATION_MS} ms`,
      });
    }
    if (z.poly.length < 3) {
      push({
        level: 'error',
        code: 'zone-poly',
        message: `盟友区 ${z.name}（#${i + 1}）的多边形少于 3 个顶点`,
      });
    }
  });

  return issues;
}

/** 是否无 error（仅有 warning 也算通过） */
export function isProgramValid(program: AutoProgram, registry?: { actions: { id: string }[] }): boolean {
  return validateProgram(program, registry).every((i) => i.level !== 'error');
}

// ============================================================ 序列化

/** 深拷贝（IR 是纯数据，JSON 往返即可） */
export function cloneProgram(program: AutoProgram): AutoProgram {
  return JSON.parse(JSON.stringify(program)) as AutoProgram;
}

/**
 * 从任意 JSON 收窄成 `AutoProgram`（服务端 / localStorage 一律不可信）。
 * 缺字段补默认；类型不符的节点被丢弃。**不抛错**。
 */
export function coerceProgram(raw: unknown): AutoProgram {
  if (typeof raw !== 'object' || raw === null) return emptyProgram();
  const rec = raw as Record<string, unknown>;

  const teamColor: TeamColor = rec.teamColor === 'BLUE' ? 'BLUE' : 'RED';

  const nodes: ProgramNode[] = Array.isArray(rec.nodes)
    ? rec.nodes.map(coerceNode).filter((n): n is ProgramNode => n !== null)
    : [];

  const allyZones: AllyZoneRecipe[] = Array.isArray(rec.allyZones)
    ? rec.allyZones
        .map(coerceAllyZone)
        .filter((z): z is AllyZoneRecipe => z !== null)
    : [];

  const globals: Globals = {};
  if (typeof rec.globals === 'object' && rec.globals !== null) {
    for (const [k, v] of Object.entries(rec.globals as Record<string, unknown>)) {
      if (typeof v === 'number' || typeof v === 'boolean' || typeof v === 'string') {
        globals[k] = v;
      }
    }
  }

  return {
    version: typeof rec.version === 'number' ? rec.version : IR_VERSION,
    name: typeof rec.name === 'string' ? rec.name : 'Untitled',
    teamColor,
    notes: typeof rec.notes === 'string' ? rec.notes : '',
    globals,
    nodes,
    allyZones,
  };
}

function coerceNode(raw: unknown): ProgramNode | null {
  if (typeof raw !== 'object' || raw === null) return null;
  const rec = raw as Record<string, unknown>;
  if (typeof rec.id !== 'string' || rec.id === '') return null;
  if (typeof rec.action !== 'string') return null;

  const laneRaw = rec.lane;
  const lane: Lane = laneRaw === 'path' || laneRaw === 'ally' ? laneRaw : 'robot';

  const tRaw = typeof rec.t === 'object' && rec.t !== null ? (rec.t as Record<string, unknown>) : {};
  const start = typeof tRaw.start === 'number' && Number.isFinite(tRaw.start) ? tRaw.start : 0;
  const dur = typeof tRaw.dur === 'number' && Number.isFinite(tRaw.dur) ? tRaw.dur : 0;
  const dk = tRaw.durKind;
  const durKind: DurKind = dk === 'estimated' || dk === 'open' ? dk : 'fixed';

  const params: Record<string, ParamValue> = {};
  if (typeof rec.params === 'object' && rec.params !== null) {
    for (const [k, v] of Object.entries(rec.params as Record<string, unknown>)) {
      if (
        typeof v === 'number' ||
        typeof v === 'boolean' ||
        typeof v === 'string' ||
        Array.isArray(v) ||
        (typeof v === 'object' && v !== null)
      ) {
        params[k] = v as ParamValue;
      }
    }
  }

  const out: Edge[] = Array.isArray(rec.out)
    ? rec.out
        .map((e): Edge | null => {
          if (typeof e !== 'object' || e === null) return null;
          const er = e as Record<string, unknown>;
          if (typeof er.to !== 'string') return null;
          const kind: EdgeKind =
            er.kind === 'timeout' || er.kind === 'gate' ? er.kind : 'onDone';
          const edge: Edge = { to: er.to, kind };
          if (typeof er.ms === 'number' && Number.isFinite(er.ms)) edge.ms = er.ms;
          if (typeof er.guard === 'string' || er.guard === null) edge.guard = er.guard;
          if (typeof er.label === 'string') edge.label = er.label;
          return edge;
        })
        .filter((e): e is Edge => e !== null)
    : [];

  const node: ProgramNode = { id: rec.id, lane, action: rec.action, t: { start, dur, durKind }, params, out };
  if (typeof rec.title === 'string') node.title = rec.title;
  if (typeof rec.note === 'string') node.note = rec.note;
  if (typeof rec.disabled === 'boolean') node.disabled = rec.disabled;
  return node;
}

function coerceAllyZone(raw: unknown, index: number): AllyZoneRecipe | null {
  if (typeof raw !== 'object' || raw === null) return null;
  const rec = raw as Record<string, unknown>;
  const startMs = typeof rec.startMs === 'number' ? rec.startMs : 0;
  const endMs = typeof rec.endMs === 'number' ? rec.endMs : 0;
  const poly: [number, number][] = Array.isArray(rec.poly)
    ? rec.poly
        .map((p): [number, number] | null => {
          if (!Array.isArray(p) || p.length < 2) return null;
          const x = Number(p[0]);
          const y = Number(p[1]);
          return Number.isFinite(x) && Number.isFinite(y) ? [x, y] : null;
        })
        .filter((p): p is [number, number] => p !== null)
    : [];
  return {
    id: typeof rec.id === 'number' ? rec.id : index + 1,
    name: typeof rec.name === 'string' ? rec.name : `ally${index + 1}`,
    startMs,
    endMs,
    poly,
    color: typeof rec.color === 'string' ? rec.color : '#f59e0b',
  };
}
