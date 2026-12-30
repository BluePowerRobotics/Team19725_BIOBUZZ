import type { APPLY_MODES, PARAM_TYPES, REF_KINDS } from './constants';

export type ParamType = (typeof PARAM_TYPES)[number];
export type ApplyMode = (typeof APPLY_MODES)[number];
export type RefKind = (typeof REF_KINDS)[number];
export type ParamValue = number | boolean | string;

/** Mirrors `ParamSpec.toJsonMap(true)` from the Java backend. */
export interface ParamSpec {
  name: string;
  type: ParamType;
  default: ParamValue;
  min?: number | null;
  max?: number | null;
  step?: number | null;
  unit?: string | null;
  options?: string[] | null;
  apply: ApplyMode;
  description?: string | null;
  ref?: RefKind;
}

/** Mirrors `ActionDescriptor.toJsonMap()` / `BuiltinActions.registry().descriptorsJson()`. */
export interface ActionDescriptor {
  id: string;
  title: string;
  category: string;
  description: string;
  params: ParamSpec[];
  events: string[];
}

/**
 * `registry.get` wraps the descriptor list as `{actions:[...]}`; `welcome`
 * embeds the same list directly. Both shapes are accepted.
 */
export type RegistryPayload = ActionDescriptor[] | { actions: ActionDescriptor[] };

/** Argument references accepted inside an AutoProgram node. */
export interface ParamRef {
  $param: string;
}
export interface PoseRef {
  $pose: string;
}
export interface ExprRef {
  $expr: string;
}
export type ArgRef = ParamRef | PoseRef | ExprRef;
export type ArgValue = ParamValue | ArgRef;

export interface NodeSpec {
  id: string;
  action: string;
  args: Record<string, ArgValue>;
  /** Positive milliseconds; omitted or 0 means no timeout (backend NodeSpec.timeoutMs). */
  timeoutMs?: number;
  /** Optional timeline window, ms from program start (backend NodeSpec.startMs/endMs). */
  startMs?: number;
  endMs?: number;
  [key: string]: unknown;
}

export type EdgeWhen = 'ON_DONE' | 'ON_TIMEOUT' | 'GATE';

export interface EdgeSpec {
  from: string;
  to: string;
  /** Defaults to ON_DONE when omitted (backend EdgeSpec.When). */
  when?: EdgeWhen;
  /** GATE condition expression; only allowed when `when` is GATE. */
  expr?: string;
}

export interface PoseSpec {
  x: number;
  y: number;
  headingDeg: number;
}

/**
 * A raw `.pp.json` document (v3/v4). AutoProgram stores it verbatim in
 * `program.paths[pathId]`; ProgramParser loads it into a PathPlan internally
 * and the raw map is never part of the saved JSON.
 */
export interface PpPose {
  x: number;
  y: number;
  headingDeg?: number;
  locked?: boolean;
  [key: string]: unknown;
}
export interface PpLine {
  id: string;
  name?: string;
  kind?: string;
  route?: string;
  headingMode?: string;
  waitBeforeMs?: number;
  waitBefore?: { durationMs: number };
  waitAfterMs?: number;
  waitAfter?: { durationMs: number };
  startPoint?: PpPose;
  endPoint?: PpPose;
  [key: string]: unknown;
}
export interface PpSequenceWait {
  kind: 'wait';
  durationMs: number;
}
export interface PpSequencePath {
  kind: 'path';
  lineId: string;
}
export type PpSequenceItem = PpSequenceWait | PpSequencePath;

export interface PpDoc {
  version: string;
  coordinateSystem?: string;
  startPoint?: PpPose;
  lines?: PpLine[];
  shapes?: unknown[];
  sequence?: PpSequenceItem[];
  [key: string]: unknown;
}

/** AutoProgram v1, exactly as the Java parser reads / writes it. */
export interface ProgramDoc {
  schema: string;
  name: string;
  teamColor?: 'RED' | 'BLUE';
  params: ParamSpec[];
  paramValues: Record<string, ParamValue>;
  poses: Record<string, PoseSpec>;
  /** Raw full `.pp.json` documents keyed by path id. */
  paths: Record<string, PpDoc>;
  nodes: NodeSpec[];
  edges: EdgeSpec[];
  entry: string;
}

export type RunState = 'IDLE' | 'RUNNING' | 'DONE' | 'STOPPED' | 'ERROR';
export type ParamStateLabel = 'applied' | 'pending' | 'needsRestart';

export interface RunnerStatus {
  state?: RunState | string;
  node?: string | null;
  lastNode?: string | null;
  lastOutcome?: string | null;
  error?: string | null;
  program?: string | null;
  programName?: string | null;
  params?: unknown;
  [key: string]: unknown;
}

export interface Telemetry {
  t?: number | null;
  state?: string | null;
  node?: string | null;
  lastNode?: string | null;
  pose?: { x: number; y: number; headingDeg?: number; heading?: number } | null;
  params?: Record<string, unknown> | null;
  [key: string]: unknown;
}

export interface ParamStatusItem {
  name: string;
  type?: string;
  apply?: string;
  value: unknown;
  state: ParamStateLabel | string;
  pending?: unknown;
}

export interface ParamsStatePayload {
  params?: ParamStatusItem[];
  restartRequired?: boolean;
  [key: string]: unknown;
}

export interface PickPose {
  x: number;
  y: number;
  headingDeg: number;
}

export interface WelcomePayload {
  apiVersion?: number;
  robot?: string;
  hostActive?: boolean;
  state?: RunnerStatus | null;
  programs?: string[];
  registry?: RegistryPayload | ActionDescriptor[];
  pick?: PickPose | null;
  [key: string]: unknown;
}

export interface ProgramLoadedPayload {
  name: string;
  program: ProgramDoc;
  warnings?: string[];
}

export interface ProgramSavePayload {
  name: string;
  program: ProgramDoc;
  warnings?: string[];
}

export interface ProgramListPayload {
  programs: string[];
}

export interface JavaSourcePayload {
  packageName: string;
  className: string;
  fileName: string;
  source: string;
}

export interface JsonErrorPayload {
  code: string;
  message: string;
}
