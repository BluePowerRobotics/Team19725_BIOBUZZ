/**
 * 编辑器状态 —— `useReducer` + Context（不引第三方状态库）。
 *
 * 设计要点：
 * - **IR 是唯一真相**：`program` 直接就是 `AutoProgram`，落盘/发送不需要再转换。
 * - **历史栈**：只有「结构性」动作进 undo 栈（≥20 步）。拖拽这类高频动作走 `coalesceKey`，
 *   同 key 的连续变更合并成一步（拖一个节点只算一次 undo）。
 * - **选择与模式**：`selectedNodeId` / `mode` 不进历史栈（撤销不该改变视图）。
 * - **派生值**：`layout` 由 `useMemo` 在 hook 里算，不进 state，避免 pxPerMs 抖动导致历史污染。
 *
 * 用法：
 * ```tsx
 * <EditorProvider><App /></EditorProvider>
 * const { program, selectedNodeId, selectNode, updateNode, undo, redo } = useEditor();
 * ```
 */

import {
  createContext,
  useCallback,
  useContext,
  useMemo,
  useReducer,
  type Dispatch,
  type ReactElement,
  type ReactNode,
} from 'react';
import {
  AUTONOMOUS_DURATION_MS,
  cloneProgram,
  emptyProgram,
  nextNodeId,
  nodeById,
  programDuration,
  validateProgram,
  type AllyZoneRecipe,
  type AutoProgram,
  type Edge,
  type Issue,
  type ProgramNode,
} from '../model/ir';
import type { Registry } from '../model/spec';
import { DEFAULT_PX_PER_MS, MAX_PX_PER_MS, MIN_PX_PER_MS, layoutLanes, type TimelineLayout } from '../model/timeline';
import { MOCK_PROGRAM, MOCK_REGISTRY } from '../transport';
import { findPreset } from '../presets';
import type { TelemetryMsg, TraceSample } from '../transport';
import type { CalibUiState } from '../components/Calib/CalibPanel';
import { EMPTY_CALIB_STATE } from '../components/Calib/CalibPanel';

// ============================================================ 类型

/** 编辑器模式（顶栏切换） */
export type EditorMode = 'edit' | 'run' | 'calib';

/** 历史栈上限 */
export const HISTORY_LIMIT = 40;

/**
 * 选中的边（节点 id + 出边下标）。
 *
 * 边没有独立 id（IR 里它挂在节点的 `out` 数组上），所以选择态用「所属节点 + 下标」表示。
 */
export interface EdgeSelection {
  /** 边的起点节点 id */
  from: string;
  /** 在该节点 `out` 里的下标 */
  index: number;
}

/** 状态 */
export interface EditorState {
  program: AutoProgram;
  /** 注册表（真机由 `registry` 消息填充；离线用 MOCK_REGISTRY） */
  registry: Registry;
  selectedNodeId: string | null;
  selectedZoneId: number | null;
  /** 选中的边（与 selectedNodeId 互斥） */
  selectedEdge: EdgeSelection | null;
  /** 调色板当前选中的 action id（双击时间轴空白处新建节点时用它） */
  paletteActionId: string | null;
  /** click-to-add 模式：点卡片选中 → 点泳道插入（触摸设备没有 HTML5 drag 时用） */
  clickToAdd: boolean;
  mode: EditorMode;
  pxPerMs: number;
  /** 播放头位置（ms），运行 / 回放共用 */
  playheadMs: number;
  /** 是否在回放（拖动时间轴） */
  scrubbing: boolean;
  /** 脏标记（有未保存修改） */
  dirty: boolean;
  /** 最近一次保存的程序名 */
  savedName: string | null;
  /** 后端连上与否（顶栏指示灯） */
  linkStatus: 'offline' | 'connecting' | 'online';
  /** 传输层种类提示（顶栏显示 mock / ws） */
  transportKind: 'mock' | 'ws';
  past: AutoProgram[];
  future: AutoProgram[];
  /** 上一次历史合并键（拖拽合并用，不进持久化） */
  lastCoalesceKey?: string;

  // ---- 运行态（实时遥测 / 录制 trace / 标定），**不进历史栈** ----
  /** 最新一帧遥测（20Hz）；`null` = 还没收到 */
  frame: TelemetryMsg | null;
  /** 已录制的 trace 采样（回放用，来自 `trace.data`） */
  trace: TraceSample[];
  /** 标定器 UI 状态 */
  calib: CalibUiState;
}

/** 动作 */
export type EditorAction =
  | { type: 'loadProgram'; program: AutoProgram; savedName?: string | null }
  | { type: 'setProgram'; program: AutoProgram }
  | { type: 'setRegistry'; registry: Registry }
  | { type: 'selectNode'; id: string | null }
  | { type: 'selectZone'; id: number | null }
  | { type: 'selectEdge'; edge: EdgeSelection | null }
  | { type: 'setPaletteAction'; actionId: string | null }
  | { type: 'setClickToAdd'; enabled: boolean }
  | { type: 'updateNode'; id: string; patch: Partial<ProgramNode>; coalesceKey?: string }
  | { type: 'addNode'; node?: ProgramNode; action?: string; lane?: ProgramNode['lane']; startMs?: number }
  | { type: 'deleteNode'; id: string }
  | { type: 'addEdge'; from: string; edge: Edge }
  | { type: 'updateEdge'; from: string; index: number; patch: Partial<Edge> }
  | { type: 'deleteEdge'; from: string; index: number }
  | { type: 'updateAllyZone'; zone: AllyZoneRecipe }
  | { type: 'addAllyZone'; zone?: AllyZoneRecipe }
  | { type: 'deleteAllyZone'; id: number }
  | { type: 'updateGlobals'; patch: Record<string, number | boolean | string> }
  | { type: 'setPxPerMs'; pxPerMs: number }
  | { type: 'setMode'; mode: EditorMode }
  | { type: 'setPlayhead'; ms: number; scrubbing?: boolean }
  | { type: 'setLinkStatus'; status: EditorState['linkStatus']; transportKind?: 'mock' | 'ws' }
  | { type: 'markSaved'; name: string }
  | { type: 'setFrame'; frame: TelemetryMsg | null }
  | { type: 'setTrace'; samples: TraceSample[] }
  | { type: 'setCalib'; patch: Partial<CalibUiState> }
  | { type: 'insertCalibNode'; node: ProgramNode }
  | { type: 'undo' }
  | { type: 'redo' }
  | { type: 'reset' };

// ============================================================ 初始状态

/** 从 URL 的 `?mode=run|calib|edit` 取初始视图（便于直接分享某个视图的链接） */
export function initialMode(): EditorMode {
  if (typeof window === 'undefined') return 'edit';
  const m = new URLSearchParams(window.location.search).get('mode');
  return m === 'run' || m === 'calib' || m === 'edit' ? m : 'edit';
}
/** 初始程序：离线演示直接用 MOCK_PROGRAM（复刻 AutoRed）
 *
 *  支持 `?preset=<id>` 直接载入某条预置——方便把「看这条自动程序」的链接发给人，
 *  也方便截图 / 冒烟测试逐条打开；id 不存在时静默回落到默认示例。
 */
export function initialProgram(): AutoProgram {
  if (typeof window === 'undefined') return cloneProgram(MOCK_PROGRAM);
  const id = new URLSearchParams(window.location.search).get('preset');
  if (id === null || id === '') return cloneProgram(MOCK_PROGRAM);
  const entry = findPreset(id);
  return cloneProgram(entry === undefined ? MOCK_PROGRAM : entry.program);
}

export function initialState(): EditorState {
  const program = initialProgram();
  return {
    program,
    registry: MOCK_REGISTRY,
    selectedNodeId: null,
    selectedZoneId: null,
    selectedEdge: null,
    paletteActionId: MOCK_REGISTRY.actions[0]?.id ?? null,
    clickToAdd: false,
    mode: initialMode(),
    pxPerMs: DEFAULT_PX_PER_MS,
    playheadMs: 0,
    scrubbing: false,
    dirty: false,
    savedName: program.name,
    linkStatus: 'offline',
    transportKind: 'mock',
    past: [],
    future: [],
    frame: null,
    trace: [],
    calib: EMPTY_CALIB_STATE,
  };
}

// ============================================================ 历史栈

/** 把当前 program 压入历史（同一 coalesceKey 的连续变更只压一次） */
function pushHistory(
  state: EditorState,
  coalesceKey?: string,
): Pick<EditorState, 'past' | 'future'> & Pick<EditorState, 'lastCoalesceKey'> {
  // 拖拽合并：同 key 的连续动作不重复入栈
  if (coalesceKey !== undefined && state.lastCoalesceKey === coalesceKey && state.past.length > 0) {
    return { past: state.past, future: [], lastCoalesceKey: coalesceKey };
  }
  const past = [...state.past, state.program];
  if (past.length > HISTORY_LIMIT) past.splice(0, past.length - HISTORY_LIMIT);
  return { past, future: [], lastCoalesceKey: coalesceKey };
}

// ============================================================ reducer

export function editorReducer(state: EditorState, action: EditorAction): EditorState {
  switch (action.type) {
    case 'loadProgram':
    case 'setProgram':
      return {
        ...state,
        program: cloneProgram(action.program),
        dirty: action.type === 'setProgram',
        savedName: action.type === 'loadProgram' ? (action.savedName ?? null) : state.savedName,
        past: [],
        future: [],
        selectedNodeId: null,
        selectedZoneId: null,
        selectedEdge: null,
        lastCoalesceKey: undefined,
      };

    case 'setRegistry':
      return { ...state, registry: action.registry };

    case 'selectNode':
      return { ...state, selectedNodeId: action.id, selectedZoneId: null, selectedEdge: null };

    case 'selectZone':
      return { ...state, selectedZoneId: action.id, selectedNodeId: null, selectedEdge: null };

    case 'selectEdge':
      return {
        ...state,
        selectedEdge: action.edge,
        selectedNodeId: action.edge === null ? state.selectedNodeId : null,
        selectedZoneId: null,
      };

    case 'setPaletteAction':
      return { ...state, paletteActionId: action.actionId };

    case 'setClickToAdd':
      return { ...state, clickToAdd: action.enabled };

    case 'updateNode': {
      const idx = state.program.nodes.findIndex((n) => n.id === action.id);
      if (idx < 0) return state;
      const nodes = state.program.nodes.slice();
      nodes[idx] = mergeNode(nodes[idx], action.patch);
      return {
        ...state,
        ...pushHistory(state, action.coalesceKey),
        program: { ...state.program, nodes },
        dirty: true,
      };
    }

    case 'addNode': {
      const id = action.node?.id ?? nextNodeId(state.program);
      const start = action.startMs ?? pickAppendStart(state.program);
      const created: ProgramNode =
        action.node !== undefined
          ? { ...action.node, id }
          : {
              id,
              lane: action.lane ?? 'robot',
              action: action.action ?? 'system.wait',
              t: { start, dur: 2000, durKind: 'estimated' },
              params: {},
              out: [],
            };
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes: [...state.program.nodes, created] },
        selectedNodeId: id,
        selectedZoneId: null,
        selectedEdge: null,
        dirty: true,
      };
    }

    case 'deleteNode': {
      if (!state.program.nodes.some((n) => n.id === action.id)) return state;
      const nodes = state.program.nodes
        .filter((n) => n.id !== action.id)
        .map((n) =>
          n.out.some((e) => e.to === action.id)
            ? { ...n, out: n.out.filter((e) => e.to !== action.id) }
            : n,
        );
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes },
        selectedNodeId: state.selectedNodeId === action.id ? null : state.selectedNodeId,
        selectedEdge: state.selectedEdge !== null && state.selectedEdge.from === action.id ? null : state.selectedEdge,
        dirty: true,
      };
    }

    case 'addEdge': {
      const idx = state.program.nodes.findIndex((n) => n.id === action.from);
      if (idx < 0) return state;
      if (!state.program.nodes.some((n) => n.id === action.edge.to)) return state;
      const nodes = state.program.nodes.slice();
      const target = nodes[idx];
      // 同 kind 同 to 的去重，避免手抖双写
      const dup = target.out.some((e) => e.to === action.edge.to && e.kind === action.edge.kind);
      nodes[idx] = dup ? target : { ...target, out: [...target.out, action.edge] };
      // 新建/命中的那条边直接成为选中项（下标在落定后的 out 上重新定位）
      const hitIndex = dup
        ? target.out.findIndex((e) => e.to === action.edge.to && e.kind === action.edge.kind)
        : target.out.length;
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes },
        selectedNodeId: null,
        selectedEdge: hitIndex >= 0 ? { from: action.from, index: hitIndex } : null,
        dirty: true,
      };
    }

    case 'updateEdge': {
      const idx = state.program.nodes.findIndex((n) => n.id === action.from);
      if (idx < 0) return state;
      const nodes = state.program.nodes.slice();
      const target = nodes[idx];
      if (action.index < 0 || action.index >= target.out.length) return state;
      const out = target.out.slice();
      out[action.index] = { ...out[action.index], ...action.patch };
      nodes[idx] = { ...target, out };
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes },
        dirty: true,
      };
    }

    case 'deleteEdge': {
      const idx = state.program.nodes.findIndex((n) => n.id === action.from);
      if (idx < 0) return state;
      const nodes = state.program.nodes.slice();
      const target = nodes[idx];
      if (action.index < 0 || action.index >= target.out.length) return state;
      nodes[idx] = { ...target, out: target.out.filter((_, i) => i !== action.index) };
      const gone = state.selectedEdge;
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes },
        selectedEdge:
          gone !== null && gone.from === action.from && gone.index === action.index ? null : gone,
        dirty: true,
      };
    }

    case 'updateAllyZone': {
      const zones = state.program.allyZones.map((z) => (z.id === action.zone.id ? action.zone : z));
      return {
        ...state,
        ...pushHistory(state, `zone:${action.zone.id}`),
        program: { ...state.program, allyZones: zones },
        dirty: true,
      };
    }

    case 'addAllyZone': {
      const nextId = state.program.allyZones.reduce((m, z) => Math.max(m, z.id), 0) + 1;
      const zone: AllyZoneRecipe = action.zone ?? {
        id: nextId,
        name: `ally${nextId}`,
        startMs: 0,
        endMs: Math.min(AUTONOMOUS_DURATION_MS, 6000),
        poly: [
          [-24, -25],
          [24, -25],
          [24, -1],
          [-24, -1],
        ],
        color: '#f59e0b',
      };
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, allyZones: [...state.program.allyZones, zone] },
        selectedZoneId: zone.id,
        dirty: true,
      };
    }

    case 'deleteAllyZone':
      return {
        ...state,
        ...pushHistory(state),
        program: {
          ...state.program,
          allyZones: state.program.allyZones.filter((z) => z.id !== action.id),
        },
        selectedZoneId: state.selectedZoneId === action.id ? null : state.selectedZoneId,
        dirty: true,
      };

    case 'updateGlobals':
      return {
        ...state,
        ...pushHistory(state, 'globals'),
        program: { ...state.program, globals: { ...state.program.globals, ...action.patch } },
        dirty: true,
      };

    case 'setPxPerMs': {
      const clamped = Math.min(MAX_PX_PER_MS, Math.max(MIN_PX_PER_MS, action.pxPerMs));
      return { ...state, pxPerMs: clamped };
    }

    case 'setMode':
      return { ...state, mode: action.mode, scrubbing: false };

    case 'setPlayhead':
      return {
        ...state,
        playheadMs: Math.max(0, Math.min(AUTONOMOUS_DURATION_MS, action.ms)),
        scrubbing: action.scrubbing ?? state.scrubbing,
      };

    case 'setLinkStatus':
      return {
        ...state,
        linkStatus: action.status,
        transportKind: action.transportKind ?? state.transportKind,
      };

    case 'markSaved':
      return { ...state, dirty: false, savedName: action.name };

    // ---- 运行态（不进历史栈） ----
    case 'setFrame':
      return { ...state, frame: action.frame };

    case 'setTrace':
      return { ...state, trace: action.samples };

    case 'setCalib':
      return { ...state, calib: { ...state.calib, ...action.patch } };

    case 'insertCalibNode': {
      // 标定产出的节点：走正常的历史栈，让用户能撤销
      const node = action.node;
      if (state.program.nodes.some((n) => n.id === node.id)) return state;
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes: [...state.program.nodes, node] },
        dirty: true,
        selectedNodeId: node.id,
        selectedEdge: null,
      };
    }

    case 'undo': {
      if (state.past.length === 0) return state;
      const past = state.past.slice();
      const prev = past.pop() as AutoProgram;
      return {
        ...state,
        program: prev,
        past,
        future: [state.program, ...state.future].slice(0, HISTORY_LIMIT),
        dirty: true,
        lastCoalesceKey: undefined,
      };
    }

    case 'redo': {
      if (state.future.length === 0) return state;
      const [next, ...rest] = state.future;
      return {
        ...state,
        program: next,
        past: [...state.past, state.program].slice(-HISTORY_LIMIT),
        future: rest,
        dirty: true,
        lastCoalesceKey: undefined,
      };
    }

    case 'reset':
      return initialState();

    default:
      return state;
  }
}

// ============================================================ 辅助

/** 合并节点补丁（`t` 是嵌套对象，要深合一以免丢掉 durKind） */
function mergeNode(node: ProgramNode, patch: Partial<ProgramNode>): ProgramNode {
  const next: ProgramNode = { ...node, ...patch };
  if (patch.t !== undefined) {
    next.t = { ...node.t, ...patch.t };
  }
  return next;
}

/** 追加新节点时的默认起点：现有结尾（含 200ms 间隙） */
function pickAppendStart(program: AutoProgram): number {
  const end = programDuration(program);
  return Math.min(AUTONOMOUS_DURATION_MS, Math.max(0, end + 200));
}

// ============================================================ Context

export interface EditorContextValue {
  state: EditorState;
  dispatch: Dispatch<EditorAction>;
  // ---- 常用派生 ----
  program: AutoProgram;
  registry: Registry;
  issues: Issue[];
  layout: TimelineLayout;
  durationMs: number;
  selectedNode: ProgramNode | undefined;
  /** 选中的边（已解析出起点节点与边本体） */
  selectedEdge: { from: ProgramNode; index: number; edge: Edge } | undefined;
  canUndo: boolean;
  canRedo: boolean;
  // ---- 便利动作 ----
  setProgram(program: AutoProgram): void;
  loadProgram(program: AutoProgram, savedName?: string | null): void;
  setRegistry(registry: Registry): void;
  selectNode(id: string | null): void;
  selectZone(id: number | null): void;
  selectEdge(edge: EdgeSelection | null): void;
  setPaletteAction(actionId: string | null): void;
  setClickToAdd(enabled: boolean): void;
  updateNode(id: string, patch: Partial<ProgramNode>, coalesceKey?: string): void;
  addNode(node?: ProgramNode, action?: string, lane?: ProgramNode['lane'], startMs?: number): void;
  deleteNode(id: string): void;
  addEdge(from: string, edge: Edge): void;
  updateEdge(from: string, index: number, patch: Partial<Edge>): void;
  deleteEdge(from: string, index: number): void;
  updateAllyZone(zone: AllyZoneRecipe): void;
  addAllyZone(zone?: AllyZoneRecipe): void;
  deleteAllyZone(id: number): void;
  setPxPerMs(pxPerMs: number): void;
  setMode(mode: EditorMode): void;
  setPlayhead(ms: number, scrubbing?: boolean): void;
  markSaved(name: string): void;
  // ---- 运行态 ----
  /** 最新遥测帧 */
  frame: TelemetryMsg | null;
  /** 已录制 trace */
  trace: TraceSample[];
  /** 标定器 UI 状态 */
  calib: CalibUiState;
  setFrame(frame: TelemetryMsg | null): void;
  setTrace(samples: TraceSample[]): void;
  setCalib(patch: Partial<CalibUiState>): void;
  /** 插入标定产出的节点（进历史栈） */
  insertCalibNode(node: ProgramNode): void;
  undo(): void;
  redo(): void;
  reset(): void;
}

const EditorContext = createContext<EditorContextValue | null>(null);

export function EditorProvider({ children }: { children: ReactNode }): ReactElement {
  const [state, dispatch] = useReducer(editorReducer, undefined, initialState);

  const layout = useMemo(() => layoutLanes(state.program, state.pxPerMs), [state.program, state.pxPerMs]);
  const issues = useMemo(() => validateProgram(state.program, state.registry), [state.program, state.registry]);
  const durationMs = useMemo(() => programDuration(state.program), [state.program]);
  const selectedNode = useMemo(
    () => (state.selectedNodeId === null ? undefined : nodeById(state.program, state.selectedNodeId)),
    [state.program, state.selectedNodeId],
  );

  const selectedEdge = useMemo(() => {
    const sel = state.selectedEdge;
    if (sel === null) return undefined;
    const from = nodeById(state.program, sel.from);
    if (from === undefined) return undefined;
    const edge = from.out[sel.index];
    if (edge === undefined) return undefined;
    return { from, index: sel.index, edge };
  }, [state.program, state.selectedEdge]);

  const value: EditorContextValue = {
    state,
    dispatch,
    program: state.program,
    registry: state.registry,
    issues,
    layout,
    durationMs,
    selectedNode,
    selectedEdge,
    canUndo: state.past.length > 0,
    canRedo: state.future.length > 0,
    // ---- 运行态 ----
    frame: state.frame,
    trace: state.trace,
    calib: state.calib,
    setFrame: useCallback((frame: TelemetryMsg | null) => {
      dispatch({ type: 'setFrame', frame });
    }, []),
    setTrace: useCallback((samples: TraceSample[]) => {
      dispatch({ type: 'setTrace', samples });
    }, []),
    setCalib: useCallback((patch: Partial<CalibUiState>) => {
      dispatch({ type: 'setCalib', patch });
    }, []),
    insertCalibNode: useCallback((node: ProgramNode) => {
      dispatch({ type: 'insertCalibNode', node });
    }, []),
    setProgram: useCallback((program: AutoProgram) => {
      dispatch({ type: 'setProgram', program });
    }, []),
    loadProgram: useCallback((program: AutoProgram, savedName?: string | null) => {
      dispatch({ type: 'loadProgram', program, savedName });
    }, []),
    setRegistry: useCallback((registry: Registry) => {
      dispatch({ type: 'setRegistry', registry });
    }, []),
    selectNode: useCallback((id: string | null) => {
      dispatch({ type: 'selectNode', id });
    }, []),
    selectZone: useCallback((id: number | null) => {
      dispatch({ type: 'selectZone', id });
    }, []),
    selectEdge: useCallback((edge: EdgeSelection | null) => {
      dispatch({ type: 'selectEdge', edge });
    }, []),
    setPaletteAction: useCallback((actionId: string | null) => {
      dispatch({ type: 'setPaletteAction', actionId });
    }, []),
    setClickToAdd: useCallback((enabled: boolean) => {
      dispatch({ type: 'setClickToAdd', enabled });
    }, []),
    updateNode: useCallback((id: string, patch: Partial<ProgramNode>, coalesceKey?: string) => {
      dispatch({ type: 'updateNode', id, patch, coalesceKey });
    }, []),
    addNode: useCallback(
      (node?: ProgramNode, action?: string, lane?: ProgramNode['lane'], startMs?: number) => {
        dispatch({
          type: 'addNode',
          ...(node !== undefined ? { node } : {}),
          ...(action !== undefined ? { action } : {}),
          ...(lane !== undefined ? { lane } : {}),
          ...(startMs !== undefined ? { startMs } : {}),
        });
      },
      [],
    ),
    deleteNode: useCallback((id: string) => {
      dispatch({ type: 'deleteNode', id });
    }, []),
    addEdge: useCallback((from: string, edge: Edge) => {
      dispatch({ type: 'addEdge', from, edge });
    }, []),
    updateEdge: useCallback((from: string, index: number, patch: Partial<Edge>) => {
      dispatch({ type: 'updateEdge', from, index, patch });
    }, []),
    deleteEdge: useCallback((from: string, index: number) => {
      dispatch({ type: 'deleteEdge', from, index });
    }, []),
    updateAllyZone: useCallback((zone: AllyZoneRecipe) => {
      dispatch({ type: 'updateAllyZone', zone });
    }, []),
    addAllyZone: useCallback((zone?: AllyZoneRecipe) => {
      dispatch({ type: 'addAllyZone', ...(zone !== undefined ? { zone } : {}) });
    }, []),
    deleteAllyZone: useCallback((id: number) => {
      dispatch({ type: 'deleteAllyZone', id });
    }, []),
    setPxPerMs: useCallback((pxPerMs: number) => {
      dispatch({ type: 'setPxPerMs', pxPerMs });
    }, []),
    setMode: useCallback((mode: EditorMode) => {
      dispatch({ type: 'setMode', mode });
    }, []),
    setPlayhead: useCallback((ms: number, scrubbing?: boolean) => {
      dispatch({ type: 'setPlayhead', ms, ...(scrubbing !== undefined ? { scrubbing } : {}) });
    }, []),    markSaved: useCallback((name: string) => {
      dispatch({ type: 'markSaved', name });
    }, []),
    undo: useCallback(() => {
      dispatch({ type: 'undo' });
    }, []),
    redo: useCallback(() => {
      dispatch({ type: 'redo' });
    }, []),
    reset: useCallback(() => {
      dispatch({ type: 'reset' });
    }, []),
  };

  return <EditorContext.Provider value={value}>{children}</EditorContext.Provider>;
}

/** 取编辑器上下文；不在 Provider 内调用会抛错（早失败优于静默 undefined） */
export function useEditor(): EditorContextValue {
  const ctx = useContext(EditorContext);
  if (ctx === null) {
    throw new Error('useEditor 必须在 <EditorProvider> 内使用');
  }
  return ctx;
}

/** 空程序（新程序按钮用） */
export function blankProgram(name = 'Untitled'): AutoProgram {
  return emptyProgram(name, 'RED');
}
