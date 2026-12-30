/**
 * `.pp.json` (v3/v4) validation, start-point patching and the sequence/wait
 * timeline model. Mirrors `PathJsonLoader.java` closely enough that anything
 * accepted here is accepted by the robot, and writes only fields the loader
 * already understands (`sequence` waits and `startPoint`).
 */
import type { PpDoc, PpLine, PpPose, PpSequenceItem, PoseSpec } from './types';

const SUPPORTED_ROUTES = ['strafeTo', 'splineTo', 'lineToX', 'lineToY', 'turn'] as const;
const SUPPORTED_HEADING_MODES = ['tangent', 'constant', 'linear', 'spline'] as const;

export interface PathIssue {
  path: string;
  message: string;
}

export interface PathValidation {
  ok: boolean;
  errors: PathIssue[];
  warnings: PathIssue[];
  doc?: PpDoc;
}

function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

function fin(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

export function clonePathDoc(doc: PpDoc): PpDoc {
  return clone(doc);
}

function flattenLine(
  raw: unknown,
  path: string,
  out: PpLine[],
  ids: Map<string, PpLine>,
  errors: PathIssue[],
  depth: number,
): void {
  if (!isObject(raw)) {
    errors.push({ path, message: 'line 必须是 JSON 对象' });
    return;
  }
  const id = raw.id;
  if (typeof id !== 'string' || id.length === 0) {
    errors.push({ path: `${path}.id`, message: 'line 缺少非空字符串 id' });
    return;
  }
  if (ids.has(id)) {
    errors.push({ path: `${path}.id`, message: `line id 重复: '${id}'` });
    return;
  }
  const kind = raw.kind === undefined ? 'atomic' : raw.kind;
  if (kind === 'compound') {
    ids.set(id, raw as unknown as PpLine);
    if (depth >= 32) {
      errors.push({ path, message: 'compound 嵌套超过 32 层' });
      return;
    }
    if (!Array.isArray(raw.segments)) {
      errors.push({ path: `${path}.segments`, message: `compound line '${id}' 缺少 segments[]` });
      return;
    }
    raw.segments.forEach((seg, index) => {
      flattenLine(seg, `${path}.segments[${index}]`, out, ids, errors, depth + 1);
    });
    return;
  }
  if (kind !== 'atomic') {
    errors.push({ path: `${path}.kind`, message: `未知 line kind '${String(kind)}'` });
    return;
  }
  // Atomic line.
  const route = raw.route;
  if (typeof route !== 'string' || !(SUPPORTED_ROUTES as readonly string[]).includes(route)) {
    errors.push({
      path: `${path}.route`,
      message: `未知 route '${String(route)}'（支持: strafeTo, splineTo, lineToX, lineToY, turn）`,
    });
  }
  const mode = raw.headingMode;
  if (typeof mode !== 'string' || !(SUPPORTED_HEADING_MODES as readonly string[]).includes(mode)) {
    errors.push({
      path: `${path}.headingMode`,
      message: `未知 headingMode '${String(mode)}'（支持: tangent, constant, linear, spline）`,
    });
  }
  const end = raw.endPoint;
  if (!isObject(end) || !fin(end.x) || !fin(end.y) || !fin(end.headingDeg)) {
    errors.push({ path: `${path}.endPoint`, message: 'endPoint 需要有限数值 x / y / headingDeg' });
  }
  for (const tangent of ['beginTangentDeg', 'endTangentDeg']) {
    if (raw[tangent] !== undefined && raw[tangent] !== null && !fin(raw[tangent])) {
      errors.push({ path: `${path}.${tangent}`, message: `${tangent} 必须是有限数值` });
    }
  }
  if (raw.reversed !== undefined && typeof raw.reversed !== 'boolean') {
    errors.push({ path: `${path}.reversed`, message: 'reversed 必须是布尔值' });
  }
  validateWait(raw, 'waitBeforeMs', 'waitBefore', path, errors);
  validateWait(raw, 'waitAfterMs', 'waitAfter', path, errors);

  const leaf = raw as unknown as PpLine;
  ids.set(id, leaf);
  out.push(leaf);
}

function validateWait(
  line: Record<string, unknown>,
  legacyKey: 'waitBeforeMs' | 'waitAfterMs',
  objectKey: 'waitBefore' | 'waitAfter',
  path: string,
  errors: PathIssue[],
): void {
  const legacy = line[legacyKey];
  if (legacy !== undefined && legacy !== null) {
    if (!fin(legacy)) {
      errors.push({ path: `${path}.${legacyKey}`, message: `${legacyKey} 必须是有限数值` });
    } else if (legacy < 0) {
      errors.push({ path: `${path}.${legacyKey}`, message: `${legacyKey} 必须 >= 0` });
    } else if (legacy >= 60000) {
      errors.push({ path: `${path}.${legacyKey}`, message: `${legacyKey} 过大（必须 < 60000 ms）` });
    }
  }
  const obj = line[objectKey];
  if (obj !== undefined && obj !== null) {
    if (!isObject(obj)) {
      errors.push({ path: `${path}.${objectKey}`, message: `${objectKey} 必须是对象` });
      return;
    }
    if (obj.durationMs !== undefined && obj.durationMs !== null) {
      if (!fin(obj.durationMs)) {
        errors.push({ path: `${path}.${objectKey}.durationMs`, message: 'durationMs 必须是有限数值' });
      } else if (obj.durationMs < 0) {
        errors.push({ path: `${path}.${objectKey}.durationMs`, message: 'durationMs 必须 >= 0' });
      } else if (obj.durationMs >= 60000) {
        errors.push({ path: `${path}.${objectKey}.durationMs`, message: 'durationMs 过大（必须 < 60000 ms）' });
      }
    }
  }
}

/**
 * Collect leaf (atomic) lines and an id->line map (compound + leaves), exactly
 * like PathJsonLoader.flattenLine. Invalid input produces errors.
 */
export function flattenPathLines(doc: PpDoc): {
  leaves: PpLine[];
  byId: Map<string, PpLine>;
  errors: PathIssue[];
} {
  const leaves: PpLine[] = [];
  const byId = new Map<string, PpLine>();
  const errors: PathIssue[] = [];
  if (!Array.isArray(doc.lines)) {
    errors.push({ path: 'lines', message: 'lines 必须是数组' });
    return { leaves, byId, errors };
  }
  doc.lines.forEach((line, index) => flattenLine(line, `lines[${index}]`, leaves, byId, errors, 0));
  return { leaves, byId, errors };
}

function validateSequence(doc: PpDoc, byId: Map<string, PpLine>, errors: PathIssue[]): void {
  const seq = doc.sequence;
  if (seq === undefined || seq === null) return;
  if (!Array.isArray(seq)) {
    errors.push({ path: 'sequence', message: 'sequence 必须是数组' });
    return;
  }
  seq.forEach((item, index) => {
    if (!isObject(item)) {
      errors.push({ path: `sequence[${index}]`, message: 'sequence 项必须是对象' });
      return;
    }
    if (item.kind === 'wait') {
      if (!fin(item.durationMs) || item.durationMs < 0) {
        errors.push({ path: `sequence[${index}].durationMs`, message: 'wait 的 durationMs 必须 >= 0' });
      }
      return;
    }
    if (item.kind === 'path') {
      if (typeof item.lineId !== 'string' || !byId.has(item.lineId)) {
        errors.push({
          path: `sequence[${index}].lineId`,
          message: `sequence 引用了未知 line '${String(item.lineId)}'`,
        });
      }
      return;
    }
    errors.push({ path: `sequence[${index}].kind`, message: `未知 sequence kind '${String(item.kind)}'` });
  });
}

/** Validate a raw `.pp.json` document and return a cloned document on success. */
export function validatePathDocument(input: unknown): PathValidation {
  const errors: PathIssue[] = [];
  const warnings: PathIssue[] = [];
  if (!isObject(input)) {
    return { ok: false, errors: [{ path: '', message: '.pp.json 根必须是 JSON 对象' }], warnings };
  }
  const version = input.version;
  if (typeof version !== 'string' || version.length === 0) {
    return { ok: false, errors: [{ path: 'version', message: '缺少字符串 version' }], warnings };
  }
  const dot = version.indexOf('.');
  const majorText = dot >= 0 ? version.slice(0, dot) : version;
  if (!/^\d+$/.test(majorText)) {
    return { ok: false, errors: [{ path: 'version', message: `无法解析 version '${version}'` }], warnings };
  }
  const major = Number(majorText);
  if (major !== 3 && major !== 4) {
    return {
      ok: false,
      errors: [
        {
          path: 'version',
          message: `不支持的路径版本 '${version}'：请从 Road Runner 可视化器重新导出 v3 或 v4`,
        },
      ],
      warnings,
    };
  }

  const coord = input.coordinateSystem;
  if (coord !== undefined && coord !== null) {
    if (typeof coord !== 'string') {
      errors.push({ path: 'coordinateSystem', message: 'coordinateSystem 必须是字符串' });
    } else if (coord !== 'roadrunner' && coord !== 'pp') {
      errors.push({ path: 'coordinateSystem', message: `未知 coordinateSystem '${coord}'` });
    }
  }

  const start = input.startPoint;
  if (!isObject(start) || !fin(start.x) || !fin(start.y) || !fin(start.headingDeg)) {
    errors.push({ path: 'startPoint', message: 'startPoint 需要有限数值 x / y / headingDeg' });
  }

  if (!Array.isArray(input.lines)) {
    errors.push({ path: 'lines', message: 'lines 必须是数组' });
  }

  const doc = clone(input) as PpDoc;
  let flat: { leaves: PpLine[]; byId: Map<string, PpLine>; errors: PathIssue[] } = {
    leaves: [],
    byId: new Map(),
    errors: [],
  };
  if (Array.isArray(input.lines)) {
    flat = flattenPathLines(doc);
    errors.push(...flat.errors);
  }
  validateSequence(doc, flat.byId, errors);

  // Non-fatal checks mirroring loader warnings.
  for (const line of flat.leaves) {
    if (line.route === 'lineToX' || line.route === 'lineToY') {
      /* Tangent warnings require simulation; left to the loader. */
      continue;
    }
  }
  if (flat.leaves.length === 0 && errors.length === 0) {
    warnings.push({ path: 'lines', message: '路径没有 atomic segment，加载后将没有任何运动命令' });
  }

  return { ok: errors.length === 0, errors, warnings, doc: errors.length === 0 ? doc : undefined };
}

export function validatePathText(text: string): PathValidation {
  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch (error) {
    return {
      ok: false,
      errors: [{ path: '', message: `JSON 解析失败: ${(error as Error).message}` }],
      warnings: [],
    };
  }
  return validatePathDocument(parsed);
}

/**
 * Canonical timeline bookkeeping:
 * - every path item is expanded to an atomic leaf line id (compound lines are
 *   flattened exactly like the loader; order is preserved),
 * - leaf ids missing from the sequence are appended in declaration order,
 * - consecutive waits are merged and zero waits dropped.
 * Returns a cloned document; the source document is never mutated.
 */
export function canonicalPathDoc(source: PpDoc): {
  doc: PpDoc;
  leaves: PpLine[];
  byId: Map<string, PpLine>;
} {
  const doc = clone(source);
  const { leaves, byId } = flattenPathLines(doc);
  const leafIds = leaves.map((line) => line.id);
  const leafIdSet = new Set(leafIds);
  const rawSeq: PpSequenceItem[] = Array.isArray(doc.sequence) ? doc.sequence : [];
  const sequence: PpSequenceItem[] = [];

  const pushWait = (durationMs: number) => {
    if (!(durationMs > 0)) return;
    const last = sequence[sequence.length - 1];
    if (last && last.kind === 'wait') {
      last.durationMs += durationMs;
    } else {
      sequence.push({ kind: 'wait', durationMs });
    }
  };

  const addPath = (id: string) => {
    const line = byId.get(id);
    if (!line) return;
    if ((line.kind ?? 'atomic') === 'compound') {
      const nested: PpLine[] = [];
      // Flatten only this compound in declaration order.
      walkCompound(line, nested, new Set());
      for (const leaf of nested) sequence.push({ kind: 'path', lineId: leaf.id });
    } else {
      sequence.push({ kind: 'path', lineId: id });
    }
  };

  for (const item of rawSeq) {
    if (item.kind === 'wait') {
      pushWait(item.durationMs);
    } else if (item.kind === 'path') {
      addPath(item.lineId);
    }
  }

  const present = new Set(
    sequence.filter((item): item is { kind: 'path'; lineId: string } => item.kind === 'path').map((item) => item.lineId),
  );
  for (const id of leafIds) {
    if (!leafIdSet.has(id)) continue;
    if (!present.has(id)) sequence.push({ kind: 'path', lineId: id });
  }
  doc.sequence = sequence;
  return { doc, leaves, byId };
}

function walkCompound(line: PpLine, out: PpLine[], seen: Set<string>): void {
  const kind = line.kind ?? 'atomic';
  if (kind === 'compound') {
    const id = line.id;
    if (seen.has(id)) return;
    seen.add(id);
    const segments = line.segments;
    if (Array.isArray(segments)) {
      for (const seg of segments) {
        if (seg && typeof seg === 'object') walkCompound(seg as PpLine, out, seen);
      }
    }
    return;
  }
  out.push(line);
}

/** Sum of consecutive leading waits / per-segment delay, derived from sequence. */
export function pathOverallStartMs(doc: PpDoc): number {
  let total = 0;
  for (const item of doc.sequence ?? []) {
    if (item.kind === 'wait') total += item.durationMs;
    else break;
  }
  return total;
}

function setLeadingStart(doc: PpDoc, seconds: number): PpDoc {
  const canonical = canonicalPathDoc(doc).doc;
  const seq = canonical.sequence ?? [];
  const firstPath = seq.findIndex((item) => item.kind === 'path');
  if (firstPath < 0) return canonical;
  const rest = seq.slice(firstPath);
  const ms = Math.max(0, seconds * 1000);
  canonical.sequence = ms > 0 ? [{ kind: 'wait', durationMs: ms }, ...rest] : rest;
  return canonical;
}

/**
 * Write "路径整体起始时间(s)" as the leading wait. The input is seconds; the
 * stored field is durationMs. Returns a fresh document.
 */
export function setPathOverallStart(source: PpDoc, seconds: number): PpDoc {
  return setLeadingStart(source, seconds);
}

/**
 * Write "该分段起始延迟(s)" as the wait immediately before the leaf's path
 * item (inserting/updating/removing it). Other waits are untouched.
 */
export function setSegmentStartDelay(source: PpDoc, lineId: string, seconds: number): PpDoc {
  const canonical = canonicalPathDoc(source).doc;
  const seq = canonical.sequence ?? [];
  let index = seq.findIndex((item) => item.kind === 'path' && item.lineId === lineId);
  if (index < 0) {
    // Leaf must be present after canonicalisation; guard for malformed docs.
    return canonical;
  }
  let waitStart = index;
  while (waitStart > 0 && seq[waitStart - 1]?.kind === 'wait') waitStart -= 1;
  const removed = index - waitStart;
  const ms = Math.max(0, seconds * 1000);
  seq.splice(waitStart, removed, ...(ms > 0 ? [{ kind: 'wait' as const, durationMs: ms }] : []));
  canonical.sequence = seq;
  return canonical;
}

/** Wrap raw JSON text as a validated path doc. Used by file pickers/tests. */
export function parsePathText(text: string): PathValidation {
  return validatePathText(text);
}

/**
 * Suggested path id from a filename: strip .pp.json / .json and replace
 * whitespace; empty names become "path".
 */
export function pathIdFromFilename(filename: string): string {
  const base = filename.replace(/\.pp\.json$/i, '').replace(/\.json$/i, '').trim();
  const id = base.replace(/\s+/g, '_');
  return id.length > 0 ? id : 'path';
}

/** Patch only the embedded start pose (x/y/headingDeg), preserving other keys. */
export function patchStartPoint(doc: PpDoc, pose: PoseSpec): PpDoc {
  const next = clone(doc);
  const existing = next.startPoint;
  next.startPoint = {
    ...(existing ?? {}),
    x: pose.x,
    y: pose.y,
    headingDeg: pose.headingDeg,
  } as PpPose;
  return next;
}

export function pathPose(doc: PpDoc): PoseSpec | null {
  const start = doc.startPoint;
  if (!start || !fin(start.x) || !fin(start.y) || !fin(start.headingDeg)) return null;
  return { x: start.x, y: start.y, headingDeg: start.headingDeg };
}

export function pathVersionLabel(doc: PpDoc): string {
  return typeof doc.version === 'string' ? doc.version : '?';
}

/* ------------------------------------------------------------------ */
/* Lane model                                                         */
/* ------------------------------------------------------------------ */

export interface PathLane {
  lineId: string;
  name: string;
  route: string;
  headingMode: string;
  /** Wait immediately before this segment (ms). */
  delayMs: number;
  /** Display-time wait block start (ms, nominal timeline). */
  waitStartMs: number;
  /** Nominal timeline start of the path block (ms). */
  startMs: number;
  /** Nominal timeline duration of the path block (ms, geometry estimate). */
  durationMs: number;
}

export interface PathTimelineModel {
  doc: PpDoc;
  lanes: PathLane[];
  /** Sum of all waits that occur before a segment. */
  totalDelayMs: number;
  /** Wait items after the final segment (kept verbatim, not editable here). */
  trailingWaitMs: number;
  /** Horizon including geometry-estimated path durations. */
  horizonMs: number;
}

/**
 * Geometry-estimated display duration. The .pp.json format contains no
 * per-segment durations, so this is a visual aid only; it is never written
 * back into the document.
 */
function estimateDurationMs(line: PpLine, prev: { x: number; y: number; headingDeg: number }): number {
  const end = line.endPoint;
  if (!end || !fin(end.x) || !fin(end.y) || !fin(end.headingDeg)) return 600;
  const route = typeof line.route === 'string' ? line.route : '';
  const distance = route === 'turn' ? 0 : Math.hypot(end.x - prev.x, end.y - prev.y);
  const heading = Math.abs(end.headingDeg - prev.headingDeg);
  const estimate = 400 + (distance / 40) * 1000 + (heading / 180) * 1000;
  return Math.max(400, Math.min(8000, Math.round(estimate)));
}

/** Build the lane/timeline view model from a canonicalised clone. */
export function buildPathTimeline(source: PpDoc): PathTimelineModel {
  const { doc, leaves, byId } = canonicalPathDoc(source);
  const seq = doc.sequence ?? [];
  const prev = { x: 0, y: 0, headingDeg: 0 };
  if (doc.startPoint && fin(doc.startPoint.x) && fin(doc.startPoint.y) && fin(doc.startPoint.headingDeg)) {
    prev.x = doc.startPoint.x;
    prev.y = doc.startPoint.y;
    prev.headingDeg = doc.startPoint.headingDeg;
  }
  const durationById = new Map<string, number>();
  for (const leaf of leaves) {
    durationById.set(leaf.id, estimateDurationMs(leaf, prev));
    const end = leaf.endPoint;
    if (end && fin(end.x) && fin(end.y) && fin(end.headingDeg)) {
      prev.x = end.x;
      prev.y = end.y;
      prev.headingDeg = end.headingDeg;
    }
  }

  const lanes: PathLane[] = [];
  let pendingWait = 0;
  let cursor = 0;
  let totalDelay = 0;
  for (const item of seq) {
    if (item.kind === 'wait') {
      pendingWait += item.durationMs;
      continue;
    }
    const leaf = byId.get(item.lineId) ?? leaves.find((candidate) => candidate.id === item.lineId);
    if (!leaf) continue;
    const durationMs = durationById.get(leaf.id) ?? 600;
    lanes.push({
      lineId: leaf.id,
      name: leaf.name ?? leaf.id,
      route: typeof leaf.route === 'string' ? leaf.route : '',
      headingMode: typeof leaf.headingMode === 'string' ? leaf.headingMode : '',
      delayMs: pendingWait,
      waitStartMs: cursor,
      startMs: cursor + pendingWait,
      durationMs,
    });
    totalDelay += pendingWait;
    cursor += pendingWait + durationMs;
    pendingWait = 0;
  }
  const trailingWaitMs = pendingWait;
  return {
    doc,
    lanes,
    totalDelayMs: totalDelay,
    trailingWaitMs,
    horizonMs: Math.max(1, cursor),
  };
}
