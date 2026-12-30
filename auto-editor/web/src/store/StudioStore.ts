/**
 * The single state model for Auto Studio.
 *
 * Program IR, selection, validation, connection, runner/telemetry, pick and
 * visualizer coordination all live here. Transports are replaceable; switching
 * between Mock and Robot must never overwrite the edited IR. Only the first
 * successful welcome auto-loads the demo program; later welcomes just refresh
 * lists/metadata.
 */
import { SCHEMA } from '../ir/constants';
import { validateProgramName } from '../ir/programName';
import { clonePathDoc, pathIdFromFilename, patchStartPoint, validatePathDocument } from '../ir/pp';
import type {
  ActionDescriptor,
  ArgValue,
  EdgeSpec,
  JavaSourcePayload,
  NodeSpec,
  ParamSpec,
  ParamValue,
  ParamsStatePayload,
  PickPose,
  PpDoc,
  ProgramDoc,
  RegistryPayload,
  RunnerStatus,
  Telemetry,
  WelcomePayload,
} from '../ir/types';
import { validateProgram, type ValidationResult } from '../ir/validator';
import { BUILTIN_REGISTRY } from '../transport/mockRegistry';
import { MockTransport } from '../transport/MockTransport';
import { defaultRobotWsUrl, RobotTransport } from '../transport/RobotTransport';
import { TransportError, type ConnectionStatus, type Transport, type TransportKind } from '../transport/types';
import { SAMPLE_PROGRAM_NAME } from '../transport/seed';

export interface Notice {
  kind: 'info' | 'success' | 'warning' | 'error';
  text: string;
  at: number;
}

export interface PickMeta {
  valid: boolean;
  confirmed: boolean;
  active: boolean;
  link: boolean;
}

export interface StudioState {
  transportKind: TransportKind;
  status: ConnectionStatus;
  robotName: string;
  hostActive: boolean;
  robotUrl: string;

  registry: ActionDescriptor[];
  programs: string[];

  program: ProgramDoc;
  activeName: string | null;
  savedSnapshot: string | null;
  dirty: boolean;

  selectedNodeId: string | null;
  selectedPathId: string | null;
  validation: ValidationResult;

  runner: RunnerStatus | null;
  telemetry: Telemetry | null;
  paramState: ParamsStatePayload | null;
  pick: PickPose | null;
  pickMeta: PickMeta;

  busy: string | null;
  error: string | null;
  notice: Notice | null;

  javaSource: JavaSourcePayload | null;

  visualizerReady: boolean;
  visualizerLoadNonce: number;
  visualizerExportNonce: number;
  autoAddVisualizerNode: boolean;

  lastRunAt: number | null;
}

export interface StudioStoreOptions {
  transport?: Transport;
  initialKind?: TransportKind;
  robotUrl?: string;
  storage?: Storage | null;
}

const EMPTY_PICK_META: PickMeta = { valid: false, confirmed: false, active: false, link: false };

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

const FALLBACK_ACTIONS: ActionDescriptor[] = [
  {
    id: 'wait',
    title: '等待',
    category: 'Utility',
    description: '等待指定秒数',
    params: [
      {
        name: 'seconds',
        type: 'number',
        default: 1,
        min: 0,
        max: 30,
        step: 0.1,
        unit: 's',
        apply: 'live',
        description: '等待时长',
      },
    ],
    events: ['ON_DONE'],
  },
];

export function canonicalJson(value: unknown): string {
  if (Array.isArray(value)) return `[${value.map((v) => canonicalJson(v)).join(',')}]`;
  if (value && typeof value === 'object') {
    const obj = value as Record<string, unknown>;
    return `{${Object.keys(obj)
      .sort()
      .map((key) => `${JSON.stringify(key)}:${canonicalJson(obj[key])}`)
      .join(',')}}`;
  }
  return JSON.stringify(value);
}

function emptyRegistry(): ActionDescriptor[] {
  return clone(FALLBACK_ACTIONS);
}

export function makeBlankProgram(name = 'untitled'): ProgramDoc {
  return {
    schema: SCHEMA,
    name,
    teamColor: 'RED',
    params: [],
    paramValues: {},
    poses: {},
    paths: {},
    nodes: [{ id: 'wait', action: 'wait', args: { seconds: 1 } }],
    edges: [],
    entry: 'wait',
  };
}

function defaultArgs(desc: ActionDescriptor | undefined): Record<string, ArgValue> {
  const args: Record<string, ArgValue> = {};
  if (!desc) return args;
  for (const spec of desc.params) {
    if (spec.ref === 'pose' || spec.ref === 'path') continue;
    args[spec.name] = spec.default;
  }
  return args;
}

function sanitizePathBase(value: string): string {
  const cleaned = value
    .trim()
    .replace(/\.pp\.json$/i, '')
    .replace(/[^A-Za-z0-9_.-]+/g, '_')
    .replace(/^_+|_+$/g, '')
    .slice(0, 64);
  return cleaned.length > 0 ? cleaned : 'path';
}

export function pathIdFor(doc: PpDoc): string {
  const candidates = [doc.id, doc.name, doc.title];
  for (const candidate of candidates) {
    if (typeof candidate === 'string' && candidate.trim().length > 0) return sanitizePathBase(candidate);
  }
  return 'path';
}

export function makeEmptyPath(start: PickPose = { x: 0, y: 0, headingDeg: 0 }): PpDoc {
  return {
    version: '4.0',
    coordinateSystem: 'roadrunner',
    startPoint: { ...start, locked: true },
    shapes: [],
    lines: [
      {
        id: 'line-1',
        name: '分段 1',
        kind: 'atomic',
        route: 'strafeTo',
        headingMode: 'tangent',
        endPoint: { x: start.x + 12, y: start.y, headingDeg: start.headingDeg },
      },
    ],
    sequence: [{ kind: 'path', lineId: 'line-1' }],
  };
}

function emptyPath(): PpDoc {
  return makeEmptyPath();
}

function normalizeImportedProgram(raw: unknown): ProgramDoc {
  const source = raw as Partial<ProgramDoc>;
  const object = <T>(value: unknown, fallback: T): T =>
    value && typeof value === 'object' && !Array.isArray(value) ? (value as T) : fallback;
  return {
    ...(source as Record<string, unknown>),
    schema: typeof source.schema === 'string' ? source.schema : '',
    name: typeof source.name === 'string' ? source.name : '',
    params: Array.isArray(source.params) ? source.params : [],
    paramValues: object<Record<string, ParamValue>>(source.paramValues, {}),
    poses: object(source.poses, {}),
    paths: object<Record<string, PpDoc>>(source.paths, {}),
    nodes: Array.isArray(source.nodes) ? source.nodes : [],
    edges: Array.isArray(source.edges) ? source.edges : [],
    entry: typeof source.entry === 'string' ? source.entry : '',
  } as ProgramDoc;
}

export function errorText(error: unknown): string {
  if (error instanceof TransportError) return `${error.code}: ${error.message}`;
  if (error instanceof Error) return error.message;
  return String(error);
}

function normalizeEdge(edge: EdgeSpec): EdgeSpec {
  const out: EdgeSpec = { from: edge.from, to: edge.to };
  if (edge.when && edge.when !== 'ON_DONE') out.when = edge.when;
  if (edge.when === 'GATE' && typeof edge.expr === 'string' && edge.expr.length > 0) out.expr = edge.expr;
  return out;
}

export class StudioStore {
  private state: StudioState;
  private readonly listeners = new Set<() => void>();
  private transport: Transport | null = null;
  private unbind: Array<() => void> = [];
  private started = false;
  private welcomeHandled = false;
  private connectToken = 0;
  private readonly robotUrlOverride: string | null;
  private readonly initialKind: TransportKind;
  private readonly injectedTransport: Transport | null;

  constructor(options: StudioStoreOptions = {}) {
    const initialRegistry = BUILTIN_REGISTRY.length > 0 ? clone(BUILTIN_REGISTRY) : emptyRegistry();
    const initialProgram = makeBlankProgram();
    const robotUrl = options.robotUrl ?? defaultRobotWsUrl();
    this.robotUrlOverride = options.robotUrl ?? null;
    this.initialKind = options.initialKind ?? 'mock';
    this.injectedTransport = options.transport ?? null;
    this.state = {
      transportKind: this.initialKind,
      status: 'disconnected',
      robotName: '',
      hostActive: false,
      robotUrl,
      registry: initialRegistry,
      programs: [],
      program: initialProgram,
      activeName: null,
      savedSnapshot: null,
      dirty: true,
      selectedNodeId: initialProgram.entry,
      selectedPathId: null,
      validation: validateProgram(initialProgram, initialRegistry),
      runner: null,
      telemetry: null,
      paramState: null,
      pick: null,
      pickMeta: { ...EMPTY_PICK_META },
      busy: null,
      error: null,
      notice: null,
      javaSource: null,
      visualizerReady: false,
      visualizerLoadNonce: 0,
      visualizerExportNonce: 0,
      autoAddVisualizerNode: true,
      lastRunAt: null,
    };
  }

  getSnapshot = (): StudioState => this.state;

  subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  private emit(): void {
    for (const listener of [...this.listeners]) listener();
  }

  private setState(patch: Partial<StudioState>): void {
    this.state = { ...this.state, ...patch };
    this.emit();
  }

  private setNotice(kind: Notice['kind'], text: string): void {
    this.setState({ notice: { kind, text, at: Date.now() } });
  }

  setError(error: string | null): void {
    this.setState({ error });
  }

  setNoticeText(kind: Notice['kind'], text: string): void {
    this.setNotice(kind, text);
  }

  clearMessages(): void {
    this.setState({ error: null, notice: null });
  }

  private fail(error: unknown, prefix?: string): void {
    const text = errorText(error);
    this.setState({ error: prefix ? `${prefix}${text}` : text });
  }

  /** Mark a UI operation as running. Returns false when another is in flight. */
  private beginBusy(label: string): boolean {
    if (this.state.busy) return false;
    this.setState({ busy: label, error: null });
    return true;
  }

  private endBusy(): void {
    this.setState({ busy: null });
  }

  private requireOnline(): boolean {
    if (!this.transport || this.state.status !== 'online') {
      this.setState({ error: '离线：当前连接不可用，编辑内容已保留' });
      return false;
    }
    return true;
  }

  // ---------------------------------------------------------------- program

  private applyProgram(
    next: ProgramDoc,
    patch: Partial<StudioState> & { selectedNodeId?: string | null; selectedPathId?: string | null } = {},
  ): void {
    const validation = validateProgram(next, this.state.registry);
    const selectedNodeId =
      patch.selectedNodeId !== undefined
        ? patch.selectedNodeId
        : this.state.selectedNodeId && next.nodes.some((n) => n.id === this.state.selectedNodeId)
          ? this.state.selectedNodeId
          : next.nodes.some((n) => n.id === next.entry)
            ? next.entry
            : (next.nodes[0]?.id ?? null);
    const pathIds = Object.keys(next.paths ?? {}).sort();
    const selectedPathId =
      patch.selectedPathId !== undefined
        ? patch.selectedPathId
        : this.state.selectedPathId && next.paths?.[this.state.selectedPathId]
          ? this.state.selectedPathId
          : (pathIds[0] ?? null);
    const savedSnapshot = patch.savedSnapshot !== undefined ? patch.savedSnapshot : this.state.savedSnapshot;
    const dirty = savedSnapshot === null || canonicalJson(next) !== savedSnapshot;
    this.setState({
      ...patch,
      program: next,
      validation,
      selectedNodeId: selectedNodeId ?? null,
      selectedPathId: selectedPathId ?? null,
      savedSnapshot,
      dirty,
    });
  }

  private editProgram(mutator: (draft: ProgramDoc) => void, patch: Partial<StudioState> = {}): ProgramDoc {
    const draft = clone(this.state.program);
    mutator(draft);
    // Any IR edit makes a previously generated Java source stale.
    this.applyProgram(draft, { javaSource: null, ...patch });
    return draft;
  }

  clearJavaSource(): void {
    this.setState({ javaSource: null });
  }

  private nonce = 0;

  newProgram(name = 'untitled'): boolean {
    const valid = validateProgramName(name);
    if (!valid.ok) {
      this.setError(`程序名无效：${valid.error}`);
      return false;
    }
    const program = makeBlankProgram(valid.name);
    this.applyProgram(program, {
      activeName: null,
      savedSnapshot: null,
      selectedNodeId: program.entry,
      selectedPathId: null,
      javaSource: null,
      error: null,
    });
    this.setNotice('info', `已新建程序 ${valid.name}`);
    return true;
  }

  setProgramName(name: string): void {
    this.editProgram((draft) => {
      draft.name = name;
    });
  }

  selectNode(id: string | null): void {
    this.setState({ selectedNodeId: id });
  }

  selectPath(id: string | null): void {
    this.setState({
      selectedPathId: id,
      visualizerLoadNonce: this.nonce++,
    });
  }

  setAutoAddVisualizerNode(value: boolean): void {
    this.setState({ autoAddVisualizerNode: value });
  }

  addNode(actionId: string, afterNodeId?: string | null): string | null {
    const desc = this.state.registry.find((a) => a.id === actionId);
    if (!desc) {
      this.setError(`未找到动作：${actionId}`);
      return null;
    }
    const draft = clone(this.state.program);
    const base = actionId.replace(/[^A-Za-z0-9_]+/g, '_') || 'node';
    let id = base;
    let counter = 2;
    while (draft.nodes.some((n) => n.id === id)) id = `${base}_${counter++}`;
    const node: NodeSpec = { id, action: desc.id, args: defaultArgs(desc) };
    const anchorId = afterNodeId ?? this.state.selectedNodeId;
    const anchorIndex = anchorId ? draft.nodes.findIndex((n) => n.id === anchorId) : -1;

    if (anchorIndex >= 0) {
      draft.nodes.splice(anchorIndex + 1, 0, node);
      const outgoing = draft.edges
        .map((edge, index) => ({ edge, index }))
        .filter(({ edge }) => edge.from === anchorId && (!edge.when || edge.when === 'ON_DONE'));
      if (outgoing.length === 1) {
        const old = outgoing[0]!;
        const target = old.edge.to;
        draft.edges.splice(old.index, 1);
        draft.edges.push({ from: anchorId!, to: id }, { from: id, to: target });
      } else {
        draft.edges.push({ from: anchorId!, to: id });
      }
    } else {
      draft.nodes.push(node);
      const last = draft.nodes[draft.nodes.length - 2];
      if (last) {
        const outgoing = draft.edges.filter((e) => e.from === last.id && (!e.when || e.when === 'ON_DONE'));
        if (outgoing.length === 0) draft.edges.push({ from: last.id, to: id });
      }
    }
    if (!draft.nodes.some((n) => n.id === draft.entry) || !draft.entry) draft.entry = id;
    this.applyProgram(draft, { selectedNodeId: id });
    this.setNotice('info', `已添加节点 ${id}`);
    return id;
  }

  updateNode(id: string, patch: Partial<NodeSpec>): void {
    const nextId = patch.id;
    this.editProgram(
      (draft) => {
        const index = draft.nodes.findIndex((n) => n.id === id);
        if (index < 0) return;
        const node = draft.nodes[index]!;
        const merged: NodeSpec = { ...node, ...patch, id: patch.id ?? id };
        draft.nodes[index] = merged;
        if (typeof patch.id === 'string' && patch.id !== id) {
          for (const edge of draft.edges) {
            if (edge.from === id) edge.from = patch.id;
            if (edge.to === id) edge.to = patch.id;
          }
          if (draft.entry === id) draft.entry = patch.id;
        }
      },
      patch.id !== undefined && patch.id !== id ? { selectedNodeId: patch.id } : {},
    );
  }

  updateNodeAction(id: string, actionId: string): void {
    const desc = this.state.registry.find((a) => a.id === actionId);
    if (!desc) {
      this.setError(`未找到动作：${actionId}`);
      return;
    }
    this.editProgram((draft) => {
      const node = draft.nodes.find((n) => n.id === id);
      if (!node) return;
      node.action = desc.id;
      node.args = defaultArgs(desc);
      delete node.timeoutMs;
    });
  }

  updateNodeArg(id: string, name: string, value: ArgValue | undefined): void {
    this.editProgram((draft) => {
      const node = draft.nodes.find((n) => n.id === id);
      if (!node) return;
      if (value === undefined) delete node.args[name];
      else node.args[name] = value;
    });
  }

  deleteNode(id: string): void {
    this.editProgram(
      (draft) => {
        const outgoingDone = draft.edges.filter((e) => e.from === id && (!e.when || e.when === 'ON_DONE'));
        const successor = outgoingDone.length === 1 ? outgoingDone[0]!.to : null;
        draft.nodes = draft.nodes.filter((n) => n.id !== id);
        draft.edges = draft.edges.filter((e) => e.from !== id && e.to !== id);
        if (successor && draft.nodes.some((n) => n.id === successor)) {
          for (const edge of draft.edges) {
            if (edge.to === id && edge.from !== successor) edge.to = successor;
          }
          if (draft.entry === id) draft.entry = successor;
        }
        if (draft.entry === id) draft.entry = draft.nodes[0]?.id ?? '';
        if (!draft.nodes.some((n) => n.id === draft.entry)) draft.entry = draft.nodes[0]?.id ?? '';
      },
      { selectedNodeId: null, selectedPathId: undefined },
    );
  }

  setEntry(id: string): void {
    this.editProgram((draft) => {
      draft.entry = id;
    });
  }

  setNodeWindow(nodeId: string, startMs: number, endMs: number): void {
    let start = Math.round(startMs);
    let end = Math.round(endMs);
    if (!Number.isFinite(start)) start = 0;
    if (!Number.isFinite(end)) end = start + 200;
    start = Math.max(0, Math.min(29_999, start));
    end = Math.max(start + 1, Math.min(30_000, end));
    if (end <= start) end = Math.min(30_000, start + 1);
    this.editProgram((draft) => {
      const node = draft.nodes.find((n) => n.id === nodeId);
      if (!node) return;
      node.startMs = start;
      node.endMs = end;
    });
  }

  addEdge(edge: EdgeSpec): void {
    this.editProgram((draft) => {
      draft.edges.push(normalizeEdge(edge));
    });
  }

  updateEdge(index: number, edge: EdgeSpec | Partial<EdgeSpec>): void {
    this.editProgram((draft) => {
      const current = draft.edges[index];
      if (!current) return;
      draft.edges[index] = normalizeEdge({ ...current, ...edge } as EdgeSpec);
    });
  }

  deleteEdge(index: number): void {
    this.editProgram((draft) => {
      draft.edges.splice(index, 1);
    });
  }

  // ----------------------------------------------------------------- params

  renameParamReferences(draft: ProgramDoc, from: string, to: string): void {
    if (from === to) return;
    const value = draft.paramValues[from];
    if (value !== undefined) {
      delete draft.paramValues[from];
      draft.paramValues[to] = value;
    }
    for (const node of draft.nodes) {
      for (const [key, arg] of Object.entries(node.args)) {
        if (arg && typeof arg === 'object' && '$param' in arg && arg.$param === from) {
          node.args[key] = { $param: to };
        }
      }
    }
    const pattern = new RegExp(`\\b${from.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}\\b`, 'g');
    for (const edge of draft.edges) {
      if (typeof edge.expr === 'string') edge.expr = edge.expr.replace(pattern, to);
    }
  }

  addParam(spec: ParamSpec): boolean {
    if (this.state.program.params.some((p) => p.name === spec.name)) {
      this.setError(`参数已存在：${spec.name}`);
      return false;
    }
    if (!/^[A-Za-z_][A-Za-z0-9_]*$/.test(spec.name)) {
      this.setError(`参数名必须匹配 [A-Za-z_][A-Za-z0-9_]*：${spec.name}`);
      return false;
    }
    this.editProgram((draft) => {
      draft.params.push({ ...spec });
      draft.paramValues[spec.name] = spec.default;
    });
    return true;
  }

  updateParam(oldName: string, spec: ParamSpec): void {
    this.editProgram((draft) => {
      const index = draft.params.findIndex((p) => p.name === oldName);
      if (index < 0) return;
      draft.params[index] = { ...spec };
      if (spec.name !== oldName) this.renameParamReferences(draft, oldName, spec.name);
      if (draft.paramValues[spec.name] === undefined) draft.paramValues[spec.name] = spec.default;
    });
  }

  removeParam(name: string): void {
    this.editProgram((draft) => {
      draft.params = draft.params.filter((p) => p.name !== name);
      delete draft.paramValues[name];
    });
  }

  setParamValue(name: string, value: ParamValue): void {
    this.editProgram((draft) => {
      draft.paramValues[name] = value;
    });
  }

  // ------------------------------------------------------------------ poses

  savePose(name: string, pose: PickPose): boolean {
    const trimmed = name.trim();
    if (!trimmed) {
      this.setError('位姿名称不能为空');
      return false;
    }
    if (!Number.isFinite(pose.x) || !Number.isFinite(pose.y) || !Number.isFinite(pose.headingDeg)) {
      this.setError('位姿必须包含有限的 x / y / headingDeg');
      return false;
    }
    const existed = Object.prototype.hasOwnProperty.call(this.state.program.poses, trimmed);
    this.editProgram((draft) => {
      draft.poses[trimmed] = { x: pose.x, y: pose.y, headingDeg: pose.headingDeg };
    });
    this.setNotice('success', `${existed ? '已覆盖' : '已保存'}位姿 ${trimmed}`);
    return true;
  }

  recordPoseFromPick(name: string): boolean {
    if (!this.state.pick) {
      this.setError('当前没有可用的选点位姿');
      return false;
    }
    return this.savePose(name, this.state.pick);
  }

  updatePose(name: string, pose: PickPose): void {
    this.editProgram((draft) => {
      if (!draft.poses[name]) return;
      draft.poses[name] = { x: pose.x, y: pose.y, headingDeg: pose.headingDeg };
    });
  }

  renamePose(oldName: string, newName: string): boolean {
    const trimmed = newName.trim();
    if (!trimmed) {
      this.setError('位姿名称不能为空');
      return false;
    }
    if (trimmed === oldName) return true;
    if (this.state.program.poses[trimmed]) {
      this.setError(`位姿已存在：${trimmed}`);
      return false;
    }
    this.editProgram((draft) => {
      const pose = draft.poses[oldName];
      if (!pose) return;
      delete draft.poses[oldName];
      draft.poses[trimmed] = pose;
      for (const node of draft.nodes) {
        for (const [key, arg] of Object.entries(node.args)) {
          if (arg && typeof arg === 'object' && '$pose' in arg && arg.$pose === oldName) {
            node.args[key] = { $pose: trimmed };
          }
        }
      }
    });
    return true;
  }

  deletePose(name: string): void {
    this.editProgram((draft) => {
      delete draft.poses[name];
    });
  }

  // ------------------------------------------------------------------ paths

  /** Resolve a collision by returning a fresh `<base>_N` id. */
  private freshPathId(base: string): string {
    let id = sanitizePathBase(base);
    let counter = 2;
    while (this.state.program.paths[id]) id = `${sanitizePathBase(base)}_${counter++}`;
    return id;
  }

  private addPathInternal(
    doc: PpDoc,
    requestedId: string,
    filename: string | undefined,
    addNode: boolean,
  ): string {
    const base = sanitizePathBase(requestedId || (filename ? pathIdFromFilename(filename) : pathIdFor(doc)));
    let id = base;
    let renamed = false;
    const existing = this.state.program.paths[base];
    if (existing) {
      if (JSON.stringify(existing) === JSON.stringify(doc)) {
        id = base;
      } else {
        id = this.freshPathId(base);
        renamed = true;
      }
    }
    let newNodeId: string | null = null;
    this.editProgram(
      (draft) => {
        draft.paths[id] = clonePathDoc(doc);
        if (addNode) {
          const desc = this.state.registry.find((a) => a.id === 'motion.followPath');
          if (desc) {
            let nodeId = 'followPath';
            let counter = 2;
            while (draft.nodes.some((n) => n.id === nodeId)) nodeId = `followPath_${counter++}`;
            const args = defaultArgs(desc);
            args.path = id;
            draft.nodes.push({ id: nodeId, action: 'motion.followPath', args });
            const tail = draft.nodes.length >= 2 ? draft.nodes[draft.nodes.length - 2]! : null;
            if (!tail) draft.entry = nodeId;
            else if (!draft.edges.some((e) => e.from === tail.id && (!e.when || e.when === 'ON_DONE'))) {
              draft.edges.push({ from: tail.id, to: nodeId });
            }
            newNodeId = nodeId;
          }
        }
      },
      { selectedPathId: id, selectedNodeId: newNodeId ?? undefined },
    );
    this.setState({ visualizerLoadNonce: this.nonce++ });
    this.setNotice(
      'success',
      `已导入路径 ${id}${renamed ? `（原名 ${base} 已存在，自动重命名）` : ''}${newNodeId ? `，并添加节点 ${newNodeId}` : ''}`,
    );
    return id;
  }

  importPathText(text: string, filename?: string, addNode = false): string | null {
    let raw: unknown;
    try {
      raw = JSON.parse(text);
    } catch (error) {
      this.setError(`路径 JSON 解析失败：${(error as Error).message}`);
      return null;
    }
    return this.importPathDocument(raw, filename, addNode);
  }

  importPathDocument(raw: unknown, filename?: string, addNode = false): string | null {
    const result = validatePathDocument(raw);
    if (!result.ok || !result.doc) {
      this.setError(`路径无效：${result.errors.map((e) => `${e.path || '根'}: ${e.message}`).join('；')}`);
      return null;
    }
    const doc = result.doc;
    const requested = filename ? pathIdFromFilename(filename) : pathIdFor(doc);
    const id = this.addPathInternal(doc, requested, filename, addNode);
    return id;
  }

  newPath(): string {
    const id = this.freshPathId('path');
    this.editProgram((draft) => {
      draft.paths[id] = emptyPath();
    });
    this.setState({ selectedPathId: id, visualizerLoadNonce: this.nonce++ });
    this.setNotice('info', `已新建空路径 ${id}`);
    return id;
  }

  replacePathDoc(id: string, raw: unknown): boolean {
    const result = validatePathDocument(raw);
    if (!result.ok || !result.doc) {
      this.setError(`路径无效：${result.errors.map((e) => `${e.path || '根'}: ${e.message}`).join('；')}`);
      return false;
    }
    this.editProgram((draft) => {
      draft.paths[id] = clonePathDoc(result.doc!);
    });
    this.setState({ visualizerLoadNonce: this.nonce++ });
    return true;
  }

  deletePath(id: string): void {
    this.editProgram((draft) => {
      delete draft.paths[id];
    });
    this.setState({ visualizerLoadNonce: this.nonce++ });
  }

  applyPoseToPathStart(pathId: string, pose: PickPose): boolean {
    const doc = this.state.program.paths[pathId];
    if (!doc) {
      this.setError(`路径不存在：${pathId}`);
      return false;
    }
    const next = patchStartPoint(clonePathDoc(doc), pose);
    const result = validatePathDocument(next);
    if (!result.ok || !result.doc) {
      this.setError(`写入 startPoint 后路径无效：${result.errors.map((e) => e.message).join('；')}`);
      return false;
    }
    this.replacePathDoc(pathId, result.doc);
    this.setNotice('success', `已将位姿写入路径 ${pathId} 的 startPoint`);
    return true;
  }

  applyPickToPathStart(pathId: string): boolean {
    if (!this.state.pick) {
      this.setError('当前没有可用的选点位姿');
      return false;
    }
    return this.applyPoseToPathStart(pathId, this.state.pick);
  }

  // ------------------------------------------------------------- visualizer

  setVisualizerReady(ready: boolean): void {
    this.setState({
      visualizerReady: ready,
      visualizerLoadNonce: ready ? this.nonce++ : this.state.visualizerLoadNonce,
      visualizerExportNonce: ready ? this.state.visualizerExportNonce : 0,
    });
  }

  markVisualizerLoaded(ok: boolean, error?: string): void {
    if (!ok) {
      this.setNotice('warning', `可视化器加载路径失败：${error ?? '未知错误'}`);
    }
  }

  loadPathInVisualizer(): void {
    this.setState({ visualizerLoadNonce: this.nonce++ });
  }

  requestVisualizerExport(): void {
    this.setState({ visualizerExportNonce: this.nonce++ });
  }

  /** Called by the iframe bridge listener when the visualizer exports a path. */
  importPathFromVisualizer(raw: unknown): string | null {
    const result = validatePathDocument(raw);
    if (!result.ok || !result.doc) {
      this.setError(`可视化器导出的路径无效：${result.errors.map((e) => `${e.path || '根'}: ${e.message}`).join('；')}`);
      return null;
    }
    const doc = result.doc;
    const selected = this.state.selectedPathId;
    const identity = pathIdFor(doc);
    const targetId =
      selected && this.state.program.paths[selected]
        ? selected
        : this.state.program.paths[identity]
          ? identity
          : null;
    if (targetId) {
      // Editing a path in the iframe and exporting it must update the path the
      // editor loaded (or the path with the same id), not clone it.
      this.editProgram(
        (draft) => {
          draft.paths[targetId] = clonePathDoc(doc);
        },
        { selectedPathId: targetId },
      );
      this.setState({ visualizerLoadNonce: this.nonce++ });
      this.setNotice('success', `已更新路径 ${targetId}`);
      return targetId;
    }
    return this.importPathDocument(raw, undefined, this.state.autoAddVisualizerNode);
  }

  // -------------------------------------------------------------- connection

  private detachTransport(): void {
    for (const off of this.unbind) off();
    this.unbind = [];
    const old = this.transport;
    this.transport = null;
    if (old) {
      try {
        old.dispose();
      } catch {
        /* ignore */
      }
    }
  }

  private async openTransport(kind: TransportKind, make: () => Transport): Promise<void> {
    const token = ++this.connectToken;
    this.detachTransport();
    this.setState({
      transportKind: kind,
      status: 'connecting',
      error: null,
      busy: this.state.busy,
      pickMeta: { ...EMPTY_PICK_META },
    });
    let transport: Transport;
    try {
      transport = make();
    } catch (error) {
      this.fail(error, '连接失败：');
      this.setState({ status: 'offline', busy: null });
      return;
    }
    this.transport = transport;
    this.bindTransport(transport);
    try {
      await transport.connect();
      if (token !== this.connectToken) return;
      if (!this.welcomeHandled) {
        this.applyWelcome((transport as unknown as { lastWelcome?: WelcomePayload }).lastWelcome ?? {
          hostActive: false,
          programs: [],
          registry: this.state.registry,
        });
      }
    } catch (error) {
      if (token !== this.connectToken) return;
      this.fail(error, '连接失败：');
      if (this.state.status !== 'offline') this.setState({ status: 'offline' });
    }
  }

  private bindTransport(transport: Transport): void {
    this.unbind = [
      transport.on('status', (status) => {
        if (transport !== this.transport) return;
        this.setState({ status });
        if (status !== 'online') {
          this.setState({
            pick: null,
            pickMeta: { ...EMPTY_PICK_META },
            paramState: null,
          });
        }
      }),
      transport.on('welcome', (welcome) => {
        if (transport !== this.transport) return;
        this.applyWelcome(welcome);
      }),
      transport.on('programState', (runner) => {
        if (transport !== this.transport) return;
        this.setState({ runner });
      }),
      transport.on('telemetry', (telemetry) => {
        if (transport !== this.transport) return;
        this.setState({ telemetry });
      }),
      transport.on('paramsState', (paramState) => {
        if (transport !== this.transport) return;
        this.setState({ paramState });
      }),
      transport.on('pickState', (pick) => {
        if (transport !== this.transport) return;
        this.setState({ pick });
      }),
      transport.on('pickMeta', (meta) => {
        if (transport !== this.transport) return;
        this.setState({ pickMeta: meta });
      }),
      transport.on('error', (error) => {
        if (transport !== this.transport) return;
        this.fail(new TransportError(error.code, error.message));
      }),
    ];
  }

  private applyWelcome(welcome: WelcomePayload): void {
    const registry = normalizeRegistry(welcome.registry) ?? this.state.registry;
    const patch: Partial<StudioState> = {
      registry,
      programs: Array.isArray(welcome.programs) ? [...welcome.programs] : this.state.programs,
      robotName: typeof welcome.robot === 'string' ? welcome.robot : this.state.robotName,
      hostActive: Boolean(welcome.hostActive),
      pick: welcome.pick ?? null,
      pickMeta: {
        valid: Boolean(welcome.pickValid ?? welcome.pick),
        confirmed: Boolean(welcome.pickConfirmed),
        active: Boolean(welcome.pickActive),
        link: this.state.status === 'online',
      },
      runner: welcome.state ?? this.state.runner,
    };
    this.setState(patch);
    if (!this.welcomeHandled) {
      this.welcomeHandled = true;
      if (this.state.activeName === null && this.state.programs.includes(SAMPLE_PROGRAM_NAME)) {
        void this.loadProgram(SAMPLE_PROGRAM_NAME).catch((error) => this.fail(error));
      }
    }
    this.setState({ validation: validateProgram(this.state.program, registry) });
  }

  private makeRobot(): Transport {
    return new RobotTransport({ url: this.robotUrlOverride ?? this.state.robotUrl });
  }

  async connectMock(): Promise<void> {
    await this.openTransport('mock', () => new MockTransport());
  }

  async connectRobot(url?: string): Promise<void> {
    const nextUrl = url?.trim() || this.state.robotUrl || defaultRobotWsUrl();
    this.setState({ robotUrl: nextUrl });
    await this.openTransport('robot', () => new RobotTransport({ url: nextUrl }));
  }

  async start(): Promise<void> {
    if (this.started) return;
    this.started = true;
    if (this.injectedTransport) {
      await this.openTransport(this.injectedTransport.kind, () => this.injectedTransport!);
    } else if (this.initialKind === 'mock') {
      await this.connectMock();
    } else {
      await this.connectRobot();
    }
  }

  disconnect(): void {
    this.connectToken++;
    this.detachTransport();
    this.setState({
      status: 'disconnected',
      hostActive: false,
      pick: null,
      pickMeta: { ...EMPTY_PICK_META },
      paramState: null,
      busy: null,
    });
  }

  dispose(): void {
    this.disconnect();
    this.listeners.clear();
  }

  // ------------------------------------------------------------- operations

  async refreshPrograms(): Promise<void> {
    if (!this.requireOnline()) return;
    try {
      const response = await this.transport!.request<{ programs: string[] }>('program.list');
      this.setState({ programs: Array.isArray(response.programs) ? [...response.programs] : [] });
    } catch (error) {
      this.fail(error);
    }
  }

  async loadProgram(name: string): Promise<boolean> {
    if (!this.state.programs.includes(name) && this.state.activeName !== name) {
      // Still allow loading (programs may be stale).
    }
    if (!this.requireOnline()) return false;
    if (!this.beginBusy(`加载 ${name}`)) return false;
    try {
      const response = await this.transport!.request<{ name: string; program: ProgramDoc; warnings?: string[] }>(
        'program.load',
        { name },
      );
      const program = normalizeImportedProgram(response.program);
      this.applyProgram(program, {
        activeName: name,
        savedSnapshot: canonicalJson(program),
        selectedNodeId: program.nodes.some((n) => n.id === program.entry) ? program.entry : (program.nodes[0]?.id ?? null),
        selectedPathId: Object.keys(program.paths).sort()[0] ?? null,
        error: null,
        javaSource: null,
        visualizerLoadNonce: this.nonce++,
      });
      if (response.warnings && response.warnings.length > 0) {
        this.setNotice('warning', `已加载 ${name}（警告：${response.warnings.join('；')}）`);
      } else {
        this.setNotice('success', `已加载程序 ${name}`);
      }
      return true;
    } catch (error) {
      this.fail(error, `加载 ${name} 失败：`);
      return false;
    } finally {
      this.endBusy();
    }
  }

  async saveProgram(): Promise<boolean> {
    return this.saveAsProgram(this.state.program.name, false);
  }

  async saveAsProgram(name: string, asNew = true): Promise<boolean> {
    if (!this.requireOnline()) return false;
    const program = clone(this.state.program);
    if (asNew || !program.name) program.name = name;
    else program.name = name;
    const validName = validateProgramName(program.name);
    if (!validName.ok) {
      this.setError(`程序名无效：${validName.error}`);
      return false;
    }
    const validation = validateProgram(program, this.state.registry);
    if (!validation.ok) {
      this.setError(`程序校验失败，未保存：${validation.errors.map((e) => e.message).join('；')}`);
      return false;
    }
    if (!this.beginBusy(asNew ? `另存为 ${program.name}` : '保存')) return false;
    const token = this.connectToken;
    try {
      const response = await this.transport!.request<{ name: string; warnings?: string[] }>('program.save', {
        name: program.name,
        program,
      });
      if (token !== this.connectToken) return false;
      const savedName = response.name || program.name;
      this.applyProgram(program, {
        activeName: savedName,
        savedSnapshot: canonicalJson(program),
        error: null,
      });
      this.setState({
        programs: this.state.programs.includes(savedName)
          ? this.state.programs
          : [...this.state.programs, savedName].sort(),
      });
      const warnings = response.warnings ?? validation.warnings.map((w) => w.message);
      this.setNotice(
        warnings.length > 0 ? 'warning' : 'success',
        `已保存程序 ${savedName}${warnings.length > 0 ? `（警告：${warnings.join('；')}）` : ''}`,
      );
      return true;
    } catch (error) {
      this.fail(error, '保存失败：');
      return false;
    } finally {
      this.endBusy();
    }
  }

  async renameProgram(newName: string): Promise<boolean> {
    return this.saveAsProgram(newName, true);
  }

  async deleteProgram(name: string): Promise<boolean> {
    if (!this.requireOnline()) return false;
    if (!this.beginBusy(`删除 ${name}`)) return false;
    try {
      await this.transport!.request('program.delete', { name });
      const active = this.state.activeName === name;
      this.setState({
        programs: this.state.programs.filter((p) => p !== name),
        ...(active ? { activeName: null, savedSnapshot: null } : {}),
      });
      if (active) {
        this.setState({ error: null });
        this.setNotice('info', `已删除程序 ${name}，当前草稿仍保留`);
      } else {
        this.setNotice('success', `已删除程序 ${name}`);
      }
      const validation = validateProgram(this.state.program, this.state.registry);
      this.setState({
        validation,
        dirty: this.state.savedSnapshot === null || canonicalJson(this.state.program) !== this.state.savedSnapshot,
      });
      return true;
    } catch (error) {
      this.fail(error, `删除 ${name} 失败：`);
      return false;
    } finally {
      this.endBusy();
    }
  }

  importProgramText(text: string): boolean {
    let raw: unknown;
    try {
      raw = JSON.parse(text);
    } catch (error) {
      this.setError(`程序 JSON 解析失败：${(error as Error).message}`);
      return false;
    }
    return this.importProgramObject(raw);
  }

  importProgramObject(raw: unknown): boolean {
    const validation = validateProgram(raw, this.state.registry);
    if (!validation.ok) {
      this.setError(`导入的程序无效：${validation.errors.map((e) => e.message).join('；')}`);
      return false;
    }
    const program = normalizeImportedProgram(raw);
    this.applyProgram(program, {
      activeName: null,
      savedSnapshot: null,
      selectedNodeId: program.nodes.some((n) => n.id === program.entry) ? program.entry : (program.nodes[0]?.id ?? null),
      selectedPathId: Object.keys(program.paths).sort()[0] ?? null,
      javaSource: null,
      error: null,
      visualizerLoadNonce: this.nonce++,
    });
    this.setNotice(
      validation.warnings.length > 0 ? 'warning' : 'success',
      `已导入程序${validation.warnings.length > 0 ? `（警告：${validation.warnings.map((w) => w.message).join('；')}）` : ''}`,
    );
    return true;
  }

  async exportJava(packageName?: string, className?: string): Promise<JavaSourcePayload | null> {
    if (!this.requireOnline()) return null;
    const validation = validateProgram(this.state.program, this.state.registry);
    if (!validation.ok) {
      this.setError(`程序校验失败，无法导出：${validation.errors.map((e) => e.message).join('；')}`);
      return null;
    }
    if (!this.beginBusy('导出 Java')) return null;
    try {
      const payload: Record<string, unknown> = { program: clone(this.state.program) };
      if (packageName && packageName.trim()) payload.packageName = packageName.trim();
      if (className && className.trim()) payload.className = className.trim();
      const response = await this.transport!.request<JavaSourcePayload>('program.export', payload);
      this.setState({ javaSource: response, error: null });
      this.setNotice('success', `已生成 ${response.fileName}`);
      return response;
    } catch (error) {
      this.fail(error, '导出失败：');
      return null;
    } finally {
      this.endBusy();
    }
  }

  async refreshState(): Promise<void> {
    if (!this.requireOnline()) return;
    try {
      const [runner, params] = await Promise.all([
        this.transport!.request<RunnerStatus>('program.state'),
        this.transport!.request<ParamsStatePayload>('params.state'),
      ]);
      this.setState({ runner, paramState: params });
    } catch (error) {
      this.fail(error);
    }
  }

  async runProgram(): Promise<boolean> {
    if (!this.requireOnline()) return false;
    if (!this.state.hostActive) {
      this.setError('机器人上没有 AutoHost OpMode 运行');
      return false;
    }
    const validation = validateProgram(this.state.program, this.state.registry);
    if (!validation.ok) {
      this.setError(`程序校验失败，无法运行：${validation.errors.map((e) => e.message).join('；')}`);
      return false;
    }
    if (!this.beginBusy('启动运行')) return false;
    try {
      const status = await this.transport!.request<RunnerStatus>('program.run', {
        program: clone(this.state.program),
      });
      this.setState({ runner: status ?? { state: 'RUNNING' }, telemetry: null, lastRunAt: Date.now(), error: null });
      this.setNotice('info', '已发送运行指令');
      try {
        const params = await this.transport!.request<ParamsStatePayload>('params.state');
        this.setState({ paramState: params });
      } catch {
        /* runner broadcast will still update the panel */
      }
      return true;
    } catch (error) {
      this.fail(error, '运行失败：');
      return false;
    } finally {
      this.endBusy();
    }
  }

  async stopProgram(): Promise<boolean> {
    if (!this.requireOnline()) return false;
    if (!this.beginBusy('停止运行')) return false;
    try {
      const status = await this.transport!.request<RunnerStatus>('program.stop');
      this.setState({ runner: status ?? { state: 'STOPPED' } });
      this.setNotice('info', '已发送停止指令');
      return true;
    } catch (error) {
      this.fail(error, '停止失败：');
      return false;
    } finally {
      this.endBusy();
    }
  }

  async setParamHot(name: string, value: unknown): Promise<boolean> {
    if (!this.requireOnline()) return false;
    try {
      const state = await this.transport!.request<ParamsStatePayload>('params.set', { name, value });
      this.setState({ paramState: state, error: null });
      this.setNotice('info', `已发送参数 ${name}`);
      return true;
    } catch (error) {
      this.fail(error, `设置参数 ${name} 失败（旧值保留）：`);
      return false;
    }
  }

  async refreshParams(): Promise<void> {
    if (!this.requireOnline()) return;
    try {
      const state = await this.transport!.request<ParamsStatePayload>('params.state');
      this.setState({ paramState: state });
    } catch (error) {
      this.fail(error);
    }
  }

  async fetchPickState(): Promise<void> {
    if (!this.requireOnline()) return;
    try {
      await this.transport!.request('pick.state');
    } catch (error) {
      this.fail(error);
    }
  }

  async recordPick(): Promise<boolean> {
    if (!this.requireOnline()) return false;
    try {
      const response = await this.transport!.request<{ pose?: PickPose }>('pick.record', {});
      if (response.pose) this.setState({ pick: response.pose });
      this.setNotice('success', '机器人已记录当前位姿');
      return true;
    } catch (error) {
      this.fail(error, '记录选点失败：');
      return false;
    }
  }
}

export function normalizeRegistry(registry: RegistryPayload | undefined | null): ActionDescriptor[] | null {
  if (!registry) return null;
  if (Array.isArray(registry)) return clone(registry);
  if (Array.isArray(registry.actions)) return clone(registry.actions);
  if (Array.isArray((registry as unknown as { registry?: unknown }).registry)) {
    return clone((registry as unknown as { registry: ActionDescriptor[] }).registry);
  }
  return null;
}

/** Filter actions for the palette; kept here so tests can exercise grouping. */
export function groupActions(actions: ActionDescriptor[]): Array<{ category: string; actions: ActionDescriptor[] }> {
  const groups = new Map<string, ActionDescriptor[]>();
  for (const action of actions) {
    const key = action.category || 'Other';
    const list = groups.get(key) ?? [];
    list.push(action);
    groups.set(key, list);
  }
  return [...groups.entries()].map(([category, list]) => ({ category, actions: list }));
}

export function selectedProgramPath(state: StudioState): PpDoc | null {
  if (!state.selectedPathId) return null;
  return state.program.paths[state.selectedPathId] ?? null;
}

export { BUILTIN_REGISTRY };
