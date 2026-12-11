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

// ============================================================ 类型

/** 编辑器模式（顶栏切换） */
export type EditorMode = 'edit' | 'run' | 'calib';

/** 历史栈上限 */
export const HISTORY_LIMIT = 40;

/** 状态 */
export interface EditorState {
  program: AutoProgram;
  /** 注册表（真机由 `registry` 消息填充；离线用 MOCK_REGISTRY） */
  registry: Registry;
  selectedNodeId: string | null;
  selectedZoneId: number | null;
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
}

/** 动作 */
export type EditorAction =
  | { type: 'loadProgram'; program: AutoProgram; savedName?: string | null }
  | { type: 'setProgram'; program: AutoProgram }
  | { type: 'setRegistry'; registry: Registry }
  | { type: 'selectNode'; id: string | null }
  | { type: 'selectZone'; id: number | null }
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
  | { type: 'undo' }
  | { type: 'redo' }
  | { type: 'reset' };

// ============================================================ 初始状态

/** 初始程序：离线演示直接用 MOCK_PROGRAM（复刻 AutoRed） */
export function initialState(): EditorState {
  return {
    program: cloneProgram(MOCK_PROGRAM),
    registry: MOCK_REGISTRY,
    selectedNodeId: null,
    selectedZoneId: null,
    mode: 'edit',
    pxPerMs: DEFAULT_PX_PER_MS,
    playheadMs: 0,
    scrubbing: false,
    dirty: false,
    savedName: MOCK_PROGRAM.name,
    linkStatus: 'offline',
    transportKind: 'mock',
    past: [],
    future: [],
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
        lastCoalesceKey: undefined,
      };

    case 'setRegistry':
      return { ...state, registry: action.registry };

    case 'selectNode':
      return { ...state, selectedNodeId: action.id, selectedZoneId: null };

    case 'selectZone':
      return { ...state, selectedZoneId: action.id, selectedNodeId: null };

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
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes },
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
      return {
        ...state,
        ...pushHistory(state),
        program: { ...state.program, nodes },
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
  canUndo: boolean;
  canRedo: boolean;
  // ---- 便利动作 ----
  setProgram(program: AutoProgram): void;
  loadProgram(program: AutoProgram, savedName?: string | null): void;
  setRegistry(registry: Registry): void;
  selectNode(id: string | null): void;
  selectZone(id: number | null): void;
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

  const value: EditorContextValue = {
    state,
    dispatch,
    program: state.program,
    registry: state.registry,
    issues,
    layout,
    durationMs,
    selectedNode,
    canUndo: state.past.length > 0,
    canRedo: state.future.length > 0,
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
    }, []),
    markSaved: useCallback((name: string) => {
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
