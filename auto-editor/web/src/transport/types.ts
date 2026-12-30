import type {
  JavaSourcePayload,
  JsonErrorPayload,
  ParamsStatePayload,
  PickPose,
  ProgramDoc,
  ProgramListPayload,
  ProgramLoadedPayload,
  ProgramSavePayload,
  RunnerStatus,
  Telemetry,
  WelcomePayload,
} from '../ir/types';

export type ConnectionStatus = 'disconnected' | 'connecting' | 'online' | 'offline';

export type TransportKind = 'mock' | 'robot';

export interface TransportEvents {
  /** Status transitions, including offline/connecting. */
  status: ConnectionStatus;
  /** Complete welcome snapshot. Emitted on subscribe (rid null) and on hello replies. */
  welcome: WelcomePayload;
  /** `program.state` broadcasts and `program.started`/`program.stopped` replies. */
  programState: RunnerStatus;
  /** `telemetry` / legacy `program.telemetry` broadcasts. */
  telemetry: Telemetry;
  /** `params.state` replies/broadcasts. */
  paramsState: ParamsStatePayload;
  /** `pick.state` broadcasts/replies; null clears the picked pose. */
  pickState: PickPose | null;
  /** Structured pick flags from the v1 `pick.state` payload. */
  pickMeta: PickStateMeta;
  /** Asynchronous errors not tied to a pending request. */
  error: JsonErrorPayload;
}

export interface Transport {
  readonly kind: TransportKind;
  readonly status: ConnectionStatus;
  connect(): Promise<WelcomePayload>;
  disconnect(): void;
  request<T = Record<string, unknown>>(type: string, payload?: Record<string, unknown>, timeoutMs?: number): Promise<T>;
  on<K extends keyof TransportEvents>(event: K, handler: (payload: TransportEvents[K]) => void): () => void;
  /** Release timers/sockets. */
  dispose(): void;
}

export class TransportError extends Error {
  readonly code: string;
  constructor(code: string, message: string) {
    super(message);
    this.name = 'TransportError';
    this.code = code;
  }
}

export interface ProgramDeletedPayload {
  name: string;
}

export interface RunRequest {
  program?: ProgramDoc;
  name?: string;
  params?: Record<string, unknown>;
}

export interface RunResult {
  status: RunnerStatus;
}

export interface PickStateMeta {
  valid: boolean;
  confirmed: boolean;
  active: boolean;
  link: boolean;
}

export interface PickRecordedPayload {
  pose: PickPose;
}

export interface ParamsSetPayload {
  values?: Record<string, unknown>;
  name?: string;
  value?: unknown;
}

export type {
  JavaSourcePayload,
  ProgramListPayload,
  ProgramLoadedPayload,
  ProgramSavePayload,
};
