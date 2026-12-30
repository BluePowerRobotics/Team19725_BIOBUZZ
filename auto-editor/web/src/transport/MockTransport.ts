/**
 * Offline Mock transport. It mirrors the robot protocol's request/reply shapes
 * closely enough for the UI to run without hardware, persists programs in
 * localStorage when available, and simulates ProgramRunner execution so run /
 * params / pick / telemetry panels are all demonstrable.
 */
import { API_VERSION } from '../ir/constants';
import { parseExpr } from '../ir/expr';
import { validateProgramName } from '../ir/programName';
import { validateProgram } from '../ir/validator';
import type {
  ActionDescriptor,
  JavaSourcePayload,
  ParamsStatePayload,
  PickPose,
  ProgramDoc,
  ProgramLoadedPayload,
  ProgramSavePayload,
  RunnerStatus,
  Telemetry,
  WelcomePayload,
} from '../ir/types';
import { RuntimeParamsMachine } from '../runtime/params';
import { generateJava, suggestClassName } from '../codegen/javaPrinter';
import { BUILTIN_REGISTRY, cloneRegistry } from './mockRegistry';
import { SAMPLE_PROGRAM_NAME, sampleProgram } from './seed';
import { TransportError, type ConnectionStatus, type Transport, type TransportEvents, type TransportKind } from './types';

export interface StorageLike {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
  removeItem(key: string): void;
}

export interface MockTransportOptions {
  storage?: StorageLike | null;
  /** Simulated duration of each node (ms). */
  nodeMs?: number;
  hostActive?: boolean;
  seedDemo?: boolean;
}

const STORAGE_KEY = 'auto-studio:mock:v2';

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

function resolveStorage(option: StorageLike | null | undefined): StorageLike | null {
  if (option !== undefined) return option;
  try {
    if (typeof globalThis !== 'undefined' && 'localStorage' in globalThis) return globalThis.localStorage as StorageLike;
  } catch {
    /* localStorage can be blocked (sandbox/private mode) */
  }
  return null;
}

const RESPONSE_FOR: Record<string, string> = {
  hello: 'welcome',
  'registry.get': 'registry',
  'program.list': 'program.list',
  'program.load': 'program.loaded',
  'program.save': 'program.saved',
  'program.delete': 'program.deleted',
  'program.export': 'program.java',
  'pick.state': 'pick.state',
  'program.run': 'program.started',
  'program.stop': 'program.stopped',
  'program.state': 'program.state',
  'params.state': 'params.state',
  'params.set': 'params.state',
  'pick.record': 'pick.recorded',
};

const HOST_TYPES = new Set([
  'program.run',
  'program.stop',
  'program.state',
  'params.state',
  'params.set',
  'pick.record',
]);

export class MockTransport implements Transport {
  readonly kind: TransportKind = 'mock';
  private currentStatus: ConnectionStatus = 'disconnected';
  private readonly listeners = new Map<keyof TransportEvents, Set<(payload: unknown) => void>>();
  private readonly storage: StorageLike | null;
  private readonly nodeMs: number;
  private readonly hostActive: boolean;
  private programs: Record<string, ProgramDoc> = {};
  private pick: PickPose | null = null;
  private pickConfirmed = false;
  private simPose: PickPose = { x: 12, y: 6, headingDeg: 45 };
  private runnerStatus: RunnerStatus = { state: 'IDLE', node: null, lastNode: null, lastOutcome: null, error: null };
  private runtime: RuntimeParamsMachine | null = null;
  private runningProgram: ProgramDoc | null = null;
  private timer: ReturnType<typeof setTimeout> | null = null;

  constructor(options: MockTransportOptions = {}) {
    this.storage = resolveStorage(options.storage);
    this.nodeMs = options.nodeMs ?? 700;
    this.hostActive = options.hostActive ?? true;
    this.loadPrograms(options.seedDemo ?? true);
  }

  get status(): ConnectionStatus {
    return this.currentStatus;
  }

  private loadPrograms(seedDemo: boolean): void {
    let restored: Record<string, ProgramDoc> | null = null;
    if (this.storage) {
      try {
        const raw = this.storage.getItem(STORAGE_KEY);
        if (raw) {
          const parsed = JSON.parse(raw) as { programs?: Record<string, ProgramDoc> };
          if (parsed && parsed.programs && typeof parsed.programs === 'object') restored = parsed.programs;
        }
      } catch {
        restored = null;
      }
    }
    if (restored && Object.keys(restored).length > 0) {
      this.programs = restored;
    } else {
      this.programs = {};
      if (seedDemo) this.programs[SAMPLE_PROGRAM_NAME] = sampleProgram(SAMPLE_PROGRAM_NAME);
    }
  }

  private persist(): void {
    if (!this.storage) return;
    try {
      this.storage.setItem(STORAGE_KEY, JSON.stringify({ programs: this.programs }));
    } catch {
      /* quota or disabled storage: keep in-memory only */
    }
  }

  /** Forget persisted Mock programs and re-seed. Useful for tests and settings. */
  reset(): void {
    if (this.storage) {
      try {
        this.storage.removeItem(STORAGE_KEY);
      } catch {
        /* ignore */
      }
    }
    this.programs = { [SAMPLE_PROGRAM_NAME]: sampleProgram(SAMPLE_PROGRAM_NAME) };
    this.persist();
  }

  get programsSnapshot(): string[] {
    return Object.keys(this.programs).sort();
  }

  connect(): Promise<WelcomePayload> {
    if (this.currentStatus !== 'online') {
      this.setStatus('online');
    }
    const welcome = this.welcome();
    this.emit('welcome', welcome);
    return Promise.resolve(welcome);
  }

  disconnect(): void {
    this.stopTimer();
    this.runtime = null;
    this.runningProgram = null;
    this.runnerStatus = { state: 'IDLE', node: null, lastNode: null, lastOutcome: null, error: null };
    this.setStatus('disconnected');
  }

  dispose(): void {
    this.disconnect();
    this.listeners.clear();
  }

  private setStatus(status: ConnectionStatus): void {
    if (this.currentStatus === status) return;
    this.currentStatus = status;
    this.emit('status', status);
  }

  private welcome(): WelcomePayload {
    return {
      apiVersion: API_VERSION,
      robot: 'Mock Robot (offline demo)',
      hostActive: this.hostActive,
      state: this.runnerStatus,
      programs: this.programsSnapshot,
      registry: cloneRegistry(),
      pick: this.pick ? { ...this.pick } : null,
      pickActive: true,
      pickValid: this.pick != null,
      pickConfirmed: this.pickConfirmed,
    };
  }

  private emitPickMeta(): void {
    this.emit('pickMeta', {
      valid: this.pick != null,
      confirmed: this.pickConfirmed,
      active: true,
      link: this.currentStatus === 'online',
    });
  }

  private emit<K extends keyof TransportEvents>(event: K, payload: TransportEvents[K]): void {
    const handlers = this.listeners.get(event);
    if (!handlers) return;
    for (const handler of [...handlers]) {
      try {
        handler(payload);
      } catch (error) {
        // A faulty listener must not break the transport loop.
        console.error('MockTransport listener failed', error);
      }
    }
  }

  on<K extends keyof TransportEvents>(event: K, handler: (payload: TransportEvents[K]) => void): () => void {
    let handlers = this.listeners.get(event);
    if (!handlers) {
      handlers = new Set();
      this.listeners.set(event, handlers);
    }
    handlers.add(handler as (payload: unknown) => void);
    return () => {
      handlers!.delete(handler as (payload: unknown) => void);
    };
  }

  /** Peek at the current transport state (used in tests). */
  get connectionStatus(): ConnectionStatus {
    return this.currentStatus;
  }

  private statusError(code: string, message: string): never {
    throw new TransportError(code, message);
  }

  private requireOnline(): void {
    if (this.currentStatus !== 'online') throw new TransportError('DISCONNECTED', 'offline: connect first');
  }

  private sortedProgramNames(): string[] {
    return Object.keys(this.programs).sort();
  }

  async request<T = Record<string, unknown>>(
    type: string,
    payload: Record<string, unknown> = {},
    _timeoutMs?: number,
  ): Promise<T> {
    this.requireOnline();
    if (!(type in RESPONSE_FOR)) {
      throw new TransportError('UNKNOWN_TYPE', `unknown message type: ${type}`);
    }
    if (HOST_TYPES.has(type) && !this.hostActive) {
      throw new TransportError('HOST_INACTIVE', 'no AutoHost OpMode is running on the robot');
    }
    // Yield once so async callers never see synchronous completion ordering
    // that differs from the WebSocket transport.
    await Promise.resolve();
    const result = this.handleRequest(type, payload);
    return result as T;
  }

  private handleRequest(type: string, payload: Record<string, unknown>): Record<string, unknown> | object {
    switch (type) {
      case 'hello':
        return this.welcome();
      case 'registry.get':
        return { actions: cloneRegistry() } satisfies { actions: ActionDescriptor[] };
      case 'program.list':
        return { programs: this.sortedProgramNames() };
      case 'program.load':
        return this.handleLoad(payload);
      case 'program.save':
        return this.handleSave(payload);
      case 'program.delete':
        return this.handleDelete(payload);
      case 'program.export':
        return this.handleExport(payload);
      case 'pick.state': {
        const body = {
          pose: this.pick ? { ...this.pick } : null,
          valid: this.pick != null,
          confirmed: this.pickConfirmed,
          active: true,
          link: true,
        };
        this.emit('pickState', body.pose);
        this.emitPickMeta();
        return body;
      }
      case 'program.run':
        return this.handleRun(payload);
      case 'program.stop':
        return this.handleStop();
      case 'program.state':
        return clone(this.runnerStatus);
      case 'params.state':
        return this.paramsState();
      case 'params.set':
        return this.handleParamsSet(payload);
      case 'pick.record':
        return this.handlePickRecord();
      default:
        throw new TransportError('UNKNOWN_TYPE', `unknown message type: ${type}`);
    }
  }

  private handleLoad(payload: Record<string, unknown>): ProgramLoadedPayload {
    const name = typeof payload.name === 'string' ? payload.name : null;
    if (!name) this.statusError('BAD_REQUEST', 'name required');
    const valid = validateProgramName(name);
    if (!valid.ok) this.statusError('BAD_REQUEST', valid.error);
    const program = this.programs[name];
    if (!program) this.statusError('NOT_FOUND', `program not found: ${name}`);
    return { name, program: clone(program) };
  }

  private handleSave(payload: Record<string, unknown>): ProgramSavePayload {
    const programRaw = payload.program;
    if (programRaw == null) this.statusError('BAD_REQUEST', 'program required');
    const program = programRaw as ProgramDoc;
    let name = typeof payload.name === 'string' ? payload.name : null;
    if (!name && program && typeof program === 'object') name = typeof program.name === 'string' ? program.name : null;
    if (!name) this.statusError('BAD_REQUEST', 'program name required');
    const validName = validateProgramName(name);
    if (!validName.ok) this.statusError('BAD_REQUEST', validName.error);
    const validation = validateProgram(program, BUILTIN_REGISTRY);
    if (!validation.ok) {
      this.statusError('PROGRAM_INVALID', validation.errors.map((e) => e.message).join('; '));
    }
    this.programs[name] = clone(program);
    this.persist();
    return { name, program: clone(program), warnings: validation.warnings.map((w) => w.message) };
  }

  private handleDelete(payload: Record<string, unknown>): { name: string } {
    const name = typeof payload.name === 'string' ? payload.name : null;
    if (!name) this.statusError('BAD_REQUEST', 'name required');
    const valid = validateProgramName(name);
    if (!valid.ok) this.statusError('BAD_REQUEST', valid.error);
    if (!Object.prototype.hasOwnProperty.call(this.programs, name)) {
      this.statusError('NOT_FOUND', `program not found: ${name}`);
    }
    delete this.programs[name];
    this.persist();
    return { name };
  }

  private handleExport(payload: Record<string, unknown>): JavaSourcePayload {
    const programRaw = payload.program;
    if (programRaw == null) this.statusError('BAD_REQUEST', 'program required');
    const program = programRaw as ProgramDoc;
    const validation = validateProgram(program, BUILTIN_REGISTRY);
    if (!validation.ok) {
      this.statusError('PROGRAM_INVALID', validation.errors.map((e) => e.message).join('; '));
    }
    try {
      const pkg = typeof payload.packageName === 'string' ? payload.packageName : null;
      const cls = typeof payload.className === 'string' && payload.className.trim().length > 0
        ? payload.className
        : suggestClassName(program);
      const out = generateJava(program, pkg, cls);
      return {
        packageName: out.packageName,
        className: out.className,
        fileName: out.fileName,
        source: out.source,
      };
    } catch (error) {
      this.statusError('PROGRAM_INVALID', (error as Error).message);
    }
  }

  private paramsState(): ParamsStatePayload {
    if (!this.runtime) return { params: [], restartRequired: false };
    return this.runtime.status();
  }

  private handleRun(payload: Record<string, unknown>): RunnerStatus {
    let program: ProgramDoc;
    if (payload.program != null) {
      program = payload.program as ProgramDoc;
      const validation = validateProgram(program, BUILTIN_REGISTRY);
      if (!validation.ok) this.statusError('PROGRAM_INVALID', validation.errors.map((e) => e.message).join('; '));
    } else if (typeof payload.name === 'string') {
      const found = this.programs[payload.name];
      if (!found) this.statusError('NOT_FOUND', `program not found: ${payload.name}`);
      program = clone(found);
    } else {
      this.statusError('BAD_REQUEST', 'program or name required');
    }

    const runtime = new RuntimeParamsMachine(program);
    const overrides = payload.params;
    if (overrides && typeof overrides === 'object' && !Array.isArray(overrides)) {
      try {
        for (const [name, value] of Object.entries(overrides as Record<string, unknown>)) runtime.set(name, value);
      } catch (error) {
        this.statusError('PARAM_INVALID', (error as Error).message);
      }
    }
    // RuntimeParams on the robot promotes pending/restart values when the
    // runner starts a fresh program.
    runtime.restart();
    runtime.beginNode();

    this.stopTimer();
    this.runningProgram = program;
    this.runtime = runtime;
    this.runningProgram = program;
    this.runnerStatus = {
      state: 'RUNNING',
      node: program.entry,
      lastNode: null,
      lastOutcome: null,
      error: null,
      program: program.name,
      programName: program.name,
      params: runtime.currentValues(),
    };
    this.emit('programState', clone(this.runnerStatus));
    this.emitTelemetry();
    this.scheduleNode();
    return clone(this.runnerStatus);
  }

  private handleStop(): RunnerStatus {
    this.stopTimer();
    if (this.runnerStatus.state === 'RUNNING') {
      this.runnerStatus = { ...this.runnerStatus, state: 'STOPPED', node: null, lastOutcome: 'STOPPED' };
      this.emit('programState', clone(this.runnerStatus));
      this.emitTelemetry();
    }
    return clone(this.runnerStatus);
  }

  private handleParamsSet(payload: Record<string, unknown>): ParamsStatePayload {
    if (!this.runtime) this.statusError('NO_PROGRAM', 'no program loaded');
    const runtime = this.runtime!;
    try {
      const values = payload.values;
      if (values && typeof values === 'object' && !Array.isArray(values)) {
        for (const [name, value] of Object.entries(values as Record<string, unknown>)) runtime.set(name, value);
      } else {
        const name = payload.name;
        if (typeof name !== 'string') this.statusError('BAD_REQUEST', 'name/value or values required');
        runtime.set(name, payload.value);
      }
    } catch (error) {
      if (error instanceof TransportError) throw error;
      this.statusError('PARAM_INVALID', (error as Error).message);
    }
    const state = runtime.status();
    this.emit('paramsState', clone(state));
    this.runnerStatus = { ...this.runnerStatus, params: runtime.currentValues() };
    this.emit('programState', clone(this.runnerStatus));
    return state;
  }

  private handlePickRecord(): { pose: PickPose } {
    this.pick = { ...this.simPose };
    this.pickConfirmed = true;
    this.emit('pickState', { ...this.pick });
    this.emitPickMeta();
    return { pose: { ...this.pick } };
  }

  private scheduleNode(): void {
    this.stopTimer();
    if (this.runnerStatus.state !== 'RUNNING' || !this.runningProgram || !this.runtime) return;
    const program = this.runningProgram;
    const nodeId = this.runnerStatus.node;
    const node = program.nodes.find((n) => n.id === nodeId);
    if (!node) {
      this.finishWithError(`node '${String(nodeId)}' not found`);
      return;
    }
    const duration = Math.max(10, this.nodeMs);
    this.timer = setTimeout(() => {
      this.timer = null;
      if (this.runnerStatus.state !== 'RUNNING' || this.currentStatus !== 'online') return;
      this.advance(node.id);
    }, duration);
  }

  private finishWithError(message: string): void {
    this.stopTimer();
    this.runnerStatus = { ...this.runnerStatus, state: 'ERROR', node: null, error: message };
    this.emit('programState', clone(this.runnerStatus));
    this.emitTelemetry();
  }

  private advance(nodeId: string): void {
    const program = this.runningProgram!;
    const runtime = this.runtime!;
    this.runnerStatus = { ...this.runnerStatus, lastNode: nodeId, lastOutcome: 'DONE' };
    this.simPose = {
      x: this.simPose.x + 0.5,
      y: this.simPose.y + 0.25,
      headingDeg: (this.simPose.headingDeg + 5) % 360,
    };

    const next = this.pickNextNode(program, nodeId, runtime);
    if (!next) {
      this.runnerStatus = { ...this.runnerStatus, state: 'DONE', node: null };
      this.emit('programState', clone(this.runnerStatus));
      this.emitTelemetry();
      return;
    }
    runtime.beginNode();
    this.runnerStatus = { ...this.runnerStatus, node: next.id, params: runtime.currentValues() };
    this.emit('programState', clone(this.runnerStatus));
    this.emitTelemetry();
    this.scheduleNode();
  }

  private pickNextNode(program: ProgramDoc, from: string, runtime: RuntimeParamsMachine): ProgramDoc['nodes'][number] | null {
    const edges = program.edges.filter((e) => e.from === from);
    const done = edges.filter((e) => !e.when || e.when === 'ON_DONE');
    for (const edge of [...done, ...edges.filter((e) => e.when === 'GATE')]) {
      if (edge.when === 'GATE' && edge.expr) {
        try {
          const parsed = parseExpr(edge.expr);
          if (!parsed.evaluate(runtime.currentValues())) continue;
        } catch {
          continue;
        }
      }
      const target = program.nodes.find((n) => n.id === edge.to);
      if (target) return target;
    }
    return null;
  }

  private stopTimer(): void {
    if (this.timer != null) {
      clearTimeout(this.timer);
      this.timer = null;
    }
  }

  private emitTelemetry(): void {
    const t: Telemetry = {
      t: Date.now(),
      state: typeof this.runnerStatus.state === 'string' ? this.runnerStatus.state : null,
      node: this.runnerStatus.node ?? null,
      lastNode: this.runnerStatus.lastNode ?? null,
      pose: { ...this.simPose },
      params: this.runtime ? (this.runtime.status() as unknown as Record<string, unknown>) : null,
    };
    this.emit('telemetry', t);
  }
}
