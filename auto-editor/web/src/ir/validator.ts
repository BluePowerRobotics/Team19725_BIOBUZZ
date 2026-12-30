/**
 * Browser-side mirror of ProgramParser.java's rules. The robot remains
 * authoritative: this validator prevents obviously invalid saves, drives
 * field-level error markers and keeps the Mock transport honest.
 */
import { SCHEMA } from './constants';
import { parseExpr, PARAM_TYPE_TO_EXPR, type ExprValueType } from './expr';
import { parseParamSpec, normalizeParamValue } from './paramSpec';
import { validatePathDocument } from './pp';
import type {
  ActionDescriptor,
  ArgValue,
  EdgeSpec,
  NodeSpec,
  ParamSpec,
  ParamValue,
  PoseSpec,
  ProgramDoc,
} from './types';

export interface ValidationIssue {
  severity: 'error' | 'warning';
  message: string;
  /** JSON-style location, e.g. `nodes[2]: argument 'seconds'`. */
  path: string;
  nodeId?: string;
  field?: string;
  edgeIndex?: number;
  poseId?: string;
  pathId?: string;
}

export interface ValidationResult {
  ok: boolean;
  errors: ValidationIssue[];
  warnings: ValidationIssue[];
  /** Descriptor lookup used by the UI; empty when the registry is missing. */
  actions: Map<string, ActionDescriptor>;
}

const TOP_LEVEL = new Set([
  'schema', 'name', 'teamColor', 'params', 'paramValues', 'poses', 'paths', 'entry', 'nodes', 'edges',
]);
const POSE_FIELDS = new Set(['x', 'y', 'headingDeg']);
const NODE_FIELDS = new Set(['id', 'action', 'args', 'timeoutMs', 'startMs', 'endMs']);
const EDGE_FIELDS = new Set(['from', 'to', 'when', 'expr']);

function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

function fin(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

export function descriptorList(registry: unknown): ActionDescriptor[] {
  if (Array.isArray(registry)) return registry as ActionDescriptor[];
  if (isObject(registry) && Array.isArray(registry.actions)) return registry.actions as ActionDescriptor[];
  return [];
}

function err(out: ValidationIssue[], message: string, path: string, extra: Partial<ValidationIssue> = {}): void {
  out.push({ severity: 'error', message, path, ...extra });
}
function warn(out: ValidationIssue[], message: string, path: string, extra: Partial<ValidationIssue> = {}): void {
  out.push({ severity: 'warning', message, path, ...extra });
}

function compileArg(
  ap: ParamSpec,
  present: boolean,
  raw: unknown,
  params: Map<string, ParamSpec>,
  poses: Record<string, PoseSpec>,
  paths: Set<string>,
  errors: string[],
): void {
  const name = ap.name;
  if (!present) {
    if (ap.ref === 'pose') {
      if (!(typeof ap.default === 'string' && Object.prototype.hasOwnProperty.call(poses, ap.default))) {
        errors.push(`argument '${name}' requires a pose reference ({"$pose": "name"})`);
      }
      return;
    }
    if (ap.ref === 'path' && !(typeof ap.default === 'string' && paths.has(ap.default))) {
      errors.push(`argument '${name}' references unknown path '${String(ap.default)}'`);
    }
    return;
  }
  if (raw === null || raw === undefined) {
    errors.push(`argument '${name}' must not be null`);
    return;
  }
  const loc = `argument '${name}'`;
  if (isObject(raw)) {
    const keys = Object.keys(raw);
    if (keys.length === 1 && keys[0] === '$param') {
      const pn = raw.$param;
      if (typeof pn !== 'string' || pn.trim().length === 0) {
        errors.push(`${loc}: $param must be a non-empty string`);
        return;
      }
      const ps = params.get(pn);
      if (!ps) {
        errors.push(`${loc} references undeclared parameter '${pn}'`);
        return;
      }
      if (ap.ref === 'pose') {
        errors.push(`${loc} expects a pose reference ({"$pose": "name"})`);
        return;
      }
      if (ap.ref === 'path' && ps.type !== 'string') {
        errors.push(`${loc}: parameter '${pn}' must be a string`);
      }
      if (PARAM_TYPE_TO_EXPR[ap.type] !== PARAM_TYPE_TO_EXPR[ps.type]) {
        errors.push(`${loc}: parameter '${pn}' has type ${ps.type}, expected ${ap.type}`);
      }
      if (ap.type === 'enum' && ps.type !== 'enum') {
        errors.push(`${loc}: parameter '${pn}' must be an enum, expected enum`);
      }
      return;
    }
    if (keys.length === 1 && keys[0] === '$pose') {
      const pn = raw.$pose;
      if (typeof pn !== 'string' || pn.trim().length === 0) {
        errors.push(`${loc}: $pose must be a non-empty string`);
        return;
      }
      if (ap.ref !== 'pose') {
        errors.push(`${loc} does not accept a pose reference ($pose)`);
        return;
      }
      if (!Object.prototype.hasOwnProperty.call(poses, pn)) {
        errors.push(`${loc} references unknown pose '${pn}'`);
      }
      return;
    }
    if (keys.length === 1 && keys[0] === '$expr') {
      const en = raw.$expr;
      if (typeof en !== 'string' || en.trim().length === 0) {
        errors.push(`${loc}: $expr must be a non-empty string`);
        return;
      }
      if (ap.ref === 'pose') {
        errors.push(`${loc} expects a pose reference ({"$pose": "name"})`);
        return;
      }
      try {
        const parsed = parseExpr(en);
        for (const v of parsed.variables) {
          if (!params.has(v)) errors.push(`${loc}: unknown parameter '${v}'`);
        }
        const typed = parsed.type(
          Object.fromEntries([...params.entries()].map(([n, s]) => [n, PARAM_TYPE_TO_EXPR[s.type]])),
        );
        const expected: ExprValueType = PARAM_TYPE_TO_EXPR[ap.type];
        if (typed !== expected) {
          errors.push(`${loc}: expression has type ${typed.toLowerCase()}, expected ${ap.type}`);
        }
      } catch (e) {
        errors.push(`${loc}: invalid expression: ${(e as Error).message}`);
      }
      return;
    }
    errors.push(`${loc} must be a literal, {"$param": "name"}, {"$pose": "name"} or {"$expr": "..."}`);
    return;
  }
  if (ap.ref === 'pose') {
    errors.push(`${loc} requires a pose reference ({"$pose": "name"})`);
    return;
  }
  let normalized: ParamValue;
  try {
    normalized = normalizeParamValue(ap, raw);
  } catch (e) {
    errors.push(`${loc}: ${(e as Error).message}`);
    return;
  }
  if (ap.ref === 'path' && !paths.has(String(normalized))) {
    errors.push(`${loc} references unknown path '${String(normalized)}'`);
  }
}

/**
 * Validate a program-shaped value. Missing fields are reported but never throw.
 */
export function validateProgram(input: unknown, registry: unknown): ValidationResult {
  const errors: ValidationIssue[] = [];
  const warnings: ValidationIssue[] = [];
  const actions = new Map<string, ActionDescriptor>();
  for (const d of descriptorList(registry)) actions.set(d.id, d);

  if (!isObject(input)) {
    err(errors, '程序根必须是 JSON 对象', 'root');
    return { ok: false, errors, warnings, actions };
  }
  const root = input;

  if (root.schema !== SCHEMA) {
    if (typeof root.schema !== 'string') err(errors, 'schema must be a string', 'schema', { field: 'schema' });
    else err(errors, `unsupported schema '${root.schema}' (expected '${SCHEMA}')`, 'schema', { field: 'schema' });
  }
  if (typeof root.name !== 'string' || root.name.trim().length === 0) {
    err(errors, "'name' must be a non-empty string", 'name', { field: 'name' });
  }
  if (root.teamColor != null && root.teamColor !== 'RED' && root.teamColor !== 'BLUE') {
    err(errors, "teamColor must be 'RED' or 'BLUE'", 'teamColor');
  }
  for (const key of Object.keys(root)) {
    if (!TOP_LEVEL.has(key)) warn(warnings, `unknown top-level field '${key}' ignored`, key);
  }

  // ---- params -----------------------------------------------------------
  const params = new Map<string, ParamSpec>();
  if (root.params != null) {
    if (!Array.isArray(root.params)) {
      err(errors, 'params must be an array', 'params');
    } else {
      root.params.forEach((raw, i) => {
        const parsed = parseParamSpec(raw, true);
        const loc = `params[${i}]`;
        if (!parsed.ok) {
          err(errors, parsed.error, loc);
          return;
        }
        const spec = parsed.spec;
        if (params.has(spec.name)) {
          err(errors, `duplicate parameter '${spec.name}'`, loc, { field: spec.name });
          return;
        }
        if ((spec.ref === 'pose' || spec.ref === 'path') && spec.type !== 'string') {
          err(errors, `param '${spec.name}': ref '${spec.ref}' requires type 'string'`, loc, { field: spec.name });
        }
        if (spec.type === 'enum' && (!spec.options || spec.options.length === 0)) {
          err(errors, `param '${spec.name}': enum requires options`, loc, { field: spec.name });
        }
        params.set(spec.name, spec);
      });
    }
  }

  // ---- poses ------------------------------------------------------------
  const poses: Record<string, PoseSpec> = {};
  if (root.poses != null) {
    if (!isObject(root.poses)) {
      err(errors, 'poses must be an object', 'poses');
    } else {
      for (const [id, raw] of Object.entries(root.poses)) {
        if (id.trim().length === 0) {
          err(errors, 'pose id must be a non-empty string', 'poses');
          continue;
        }
        const loc = `poses.${id}`;
        if (!isObject(raw)) {
          err(errors, 'pose must be an object', loc, { poseId: id });
          continue;
        }
        for (const key of Object.keys(raw)) {
          if (!POSE_FIELDS.has(key)) warn(warnings, `${loc}: unknown field '${key}' ignored`, `${loc}.${key}`, { poseId: id });
        }
        if (!fin(raw.x) || !fin(raw.y) || !fin(raw.headingDeg)) {
          err(errors, 'pose requires finite x / y / headingDeg', loc, { poseId: id });
          continue;
        }
        poses[id] = { x: raw.x, y: raw.y, headingDeg: raw.headingDeg };
      }
    }
  }

  // ---- paths ------------------------------------------------------------
  const pathIds = new Set<string>();
  if (root.paths != null) {
    if (!isObject(root.paths)) {
      err(errors, 'paths must be an object', 'paths');
    } else {
      for (const [id, raw] of Object.entries(root.paths)) {
        const loc = `paths.${id}`;
        if (id.trim().length === 0) {
          err(errors, 'path id must be a non-empty string', 'paths');
          continue;
        }
        if (!isObject(raw)) {
          err(errors, 'path document must be an object', loc, { pathId: id });
          continue;
        }
        pathIds.add(id);
        const checked = validatePathDocument(raw);
        for (const issue of checked.errors) {
          err(errors, issue.path ? `${issue.path}: ${issue.message}` : issue.message, loc, { pathId: id, field: issue.path });
        }
        for (const issue of checked.warnings) {
          warn(warnings, issue.path ? `${issue.path}: ${issue.message}` : issue.message, loc, { pathId: id });
        }
      }
    }
  }

  // ---- paramValues ------------------------------------------------------
  if (root.paramValues != null) {
    if (!isObject(root.paramValues)) {
      err(errors, 'paramValues must be an object', 'paramValues');
    } else {
      for (const [name, raw] of Object.entries(root.paramValues)) {
        const spec = params.get(name);
        if (!spec) {
          err(errors, `paramValues references undeclared parameter '${name}'`, `paramValues.${name}`);
          continue;
        }
        let normalized: ParamValue;
        try {
          normalized = normalizeParamValue(spec, raw);
        } catch (e) {
          err(errors, `paramValues.${name}: ${(e as Error).message}`, `paramValues.${name}`);
          continue;
        }
        if (spec.ref === 'path' && !pathIds.has(String(normalized))) {
          err(errors, `paramValues.${name}: references unknown path '${String(normalized)}'`, `paramValues.${name}`);
        }
      }
    }
  }
  for (const spec of params.values()) {
    if (spec.ref === 'path' && !(typeof spec.default === 'string' && pathIds.has(spec.default))) {
      err(errors, `param '${spec.name}': default references unknown path '${String(spec.default)}'`, 'paramValues');
    }
  }

  // ---- entry & nodes ----------------------------------------------------
  const entry = root.entry;
  if (entry == null) err(errors, "missing required field 'entry'", 'entry', { field: 'entry' });
  else if (typeof entry !== 'string' || entry.trim().length === 0) {
    err(errors, 'entry must be a non-empty string', 'entry', { field: 'entry' });
  }

  const nodeIds = new Set<string>();
  const nodeList = Array.isArray(root.nodes) ? root.nodes : [];
  if (root.nodes == null) err(errors, "missing required field 'nodes'", 'nodes');
  else if (!Array.isArray(root.nodes)) err(errors, 'nodes must be an array', 'nodes');
  else if (root.nodes.length === 0) err(errors, 'nodes must be a non-empty array', 'nodes');

  nodeList.forEach((raw, i) => {
    const node = raw as Partial<NodeSpec> & Record<string, unknown>;
    const loc = `nodes[${i}]`;
    if (!isObject(raw)) {
      err(errors, 'node must be an object', loc);
      return;
    }
    const id = node.id;
    let nodeId: string | undefined;
    if (typeof id !== 'string' || id.trim().length === 0) {
      err(errors, "'id' must be a non-empty string", `${loc}.id`, { field: 'id' });
    } else {
      nodeId = id;
      if (nodeIds.has(id)) err(errors, `duplicate node id '${id}'`, `${loc}.id`, { nodeId, field: 'id' });
      nodeIds.add(id);
    }
    const action = node.action;
    if (typeof action !== 'string' || action.trim().length === 0) {
      err(errors, "'action' must be a non-empty string", `${loc}.action`, { nodeId, field: 'action' });
    } else if (!actions.has(action)) {
      err(errors, `unknown action '${action}'`, `${loc}.action`, { nodeId, field: 'action' });
    }
    for (const key of Object.keys(node)) {
      if (!NODE_FIELDS.has(key)) warn(warnings, `node '${String(id ?? i)}': unknown field '${key}' ignored`, `${loc}.${key}`, { nodeId });
    }
    const desc = typeof action === 'string' ? actions.get(action) : undefined;
    const argMap = isObject(node.args) ? node.args : {};
    if (node.args != null && !isObject(node.args)) {
      err(errors, 'args must be an object', `${loc}.args`, { nodeId, field: 'args' });
    }
    if (desc) {
      for (const argName of Object.keys(argMap)) {
        if (!desc.params.some((p) => p.name === argName)) {
          err(errors, `node '${String(id ?? i)}': unknown argument '${argName}' for action '${action}'`, `${loc}.args.${argName}`, {
            nodeId,
            field: `args.${argName}`,
          });
        }
      }
      for (const ap of desc.params) {
        const present = Object.prototype.hasOwnProperty.call(argMap, ap.name);
        const argErrors: string[] = [];
        compileArg(ap, present, argMap[ap.name], params, poses, pathIds, argErrors);
        for (const message of argErrors) {
          const full = nodeId ? `node '${nodeId}': ${message}` : `${loc}: ${message}`;
          err(errors, full, `${loc}.args.${ap.name}`, { nodeId, field: `args.${ap.name}` });
        }
      }
    }
    // timeline / timeout
    if (node.timeoutMs != null) {
      if (!fin(node.timeoutMs) || !Number.isInteger(node.timeoutMs) || node.timeoutMs <= 0) {
        err(errors, 'timeoutMs must be a positive integer', `${loc}.timeoutMs`, { nodeId, field: 'timeoutMs' });
      } else if (node.timeoutMs > Number.MAX_SAFE_INTEGER / 2) {
        err(errors, 'timeoutMs is too large', `${loc}.timeoutMs`, { nodeId, field: 'timeoutMs' });
      }
    }
    const parseMs = (key: 'startMs' | 'endMs'): number => {
      const v = node[key];
      if (v == null) return -1;
      if (!fin(v) || !Number.isInteger(v) || v < 0) {
        err(errors, `${key} must be a non-negative integer`, `${loc}.${key}`, { nodeId, field: key });
        return -2;
      }
      if (v > Number.MAX_SAFE_INTEGER / 2) {
        err(errors, `${key} is too large`, `${loc}.${key}`, { nodeId, field: key });
        return -2;
      }
      return v;
    };
    let startMs = parseMs('startMs');
    const endMs = parseMs('endMs');
    if (endMs >= 0 && startMs < 0) startMs = 0;
    if (endMs >= 0 && startMs >= 0 && endMs <= startMs) {
      err(errors, 'endMs must be greater than startMs', `${loc}.endMs`, { nodeId, field: 'endMs' });
    }
  });

  if (typeof entry === 'string' && entry.trim().length > 0 && !nodeIds.has(entry)) {
    err(errors, `entry references unknown node '${entry}'`, 'entry', { field: 'entry' });
  }

  // ---- edges ------------------------------------------------------------
  const edges = Array.isArray(root.edges) ? root.edges : [];
  if (root.edges != null && !Array.isArray(root.edges)) err(errors, 'edges must be an array', 'edges');
  edges.forEach((raw, i) => {
    const loc = `edges[${i}]`;
    if (!isObject(raw)) {
      err(errors, 'edge must be an object', loc, { edgeIndex: i });
      return;
    }
    const e = raw as Partial<EdgeSpec> & Record<string, unknown>;
    for (const key of Object.keys(e)) {
      if (!EDGE_FIELDS.has(key)) warn(warnings, `edge '${i}': unknown field '${key}' ignored`, `${loc}.${key}`, { edgeIndex: i });
    }
    if (typeof e.from !== 'string' || e.from.trim().length === 0) {
      err(errors, "'from' must be a non-empty string", `${loc}.from`, { edgeIndex: i, field: 'from' });
    } else if (!nodeIds.has(e.from)) {
      err(errors, `unknown from node '${e.from}'`, `${loc}.from`, { edgeIndex: i, field: 'from' });
    }
    if (typeof e.to !== 'string' || e.to.trim().length === 0) {
      err(errors, "'to' must be a non-empty string", `${loc}.to`, { edgeIndex: i, field: 'to' });
    } else if (!nodeIds.has(e.to)) {
      err(errors, `unknown to node '${e.to}'`, `${loc}.to`, { edgeIndex: i, field: 'to' });
    }
    if (e.when != null && e.when !== 'ON_DONE' && e.when !== 'ON_TIMEOUT' && e.when !== 'GATE') {
      err(errors, `unknown edge when '${String(e.when)}'`, `${loc}.when`, { edgeIndex: i, field: 'when' });
    }
    const when = e.when ?? 'ON_DONE';
    if (when === 'GATE') {
      if (typeof e.expr !== 'string' || e.expr.trim().length === 0) {
        err(errors, "GATE edge requires a non-empty 'expr' string", `${loc}.expr`, { edgeIndex: i, field: 'expr' });
      } else {
        try {
          const gate = parseExpr(e.expr);
          for (const v of gate.variables) {
            if (!params.has(v)) err(errors, `unknown parameter '${v}'`, `${loc}.expr`, { edgeIndex: i, field: 'expr' });
          }
          const typed = gate.type(
            Object.fromEntries([...params.entries()].map(([n, s]) => [n, PARAM_TYPE_TO_EXPR[s.type]])),
          );
          if (typed !== 'BOOLEAN') {
            err(errors, 'gate expression must be boolean', `${loc}.expr`, { edgeIndex: i, field: 'expr' });
          }
        } catch (ex) {
          err(errors, `invalid expression: ${(ex as Error).message}`, `${loc}.expr`, { edgeIndex: i, field: 'expr' });
        }
      }
    } else if (e.expr != null) {
      err(errors, "'expr' is only allowed on GATE edges", `${loc}.expr`, { edgeIndex: i, field: 'expr' });
    }
  });

  // ---- unconditional cycle detection (ON_DONE only) ---------------------
  const next = new Map<string, string[]>();
  for (const id of nodeIds) next.set(id, []);
  for (const raw of edges) {
    if (!isObject(raw)) continue;
    const when = (raw as Record<string, unknown>).when ?? 'ON_DONE';
    if (when === 'ON_DONE' && typeof raw.from === 'string' && typeof raw.to === 'string') {
      next.get(raw.from)?.push(raw.to);
    }
  }
  const color = new Map<string, 0 | 1 | 2>();
  for (const id of nodeIds) color.set(id, 0);
  let cycleMessage: string | null = null;
  for (const start of nodeIds) {
    if (color.get(start) !== 0) continue;
    const path: string[] = [];
    const stack: string[] = [start];
    const stackIdx = new Map<string, number>([[start, 0]]);
    color.set(start, 1);
    path.push(start);
    while (stack.length > 0 && cycleMessage === null) {
      const cur = stack[stack.length - 1]!;
      const outs = next.get(cur) ?? [];
      const idx = stackIdx.get(cur) ?? 0;
      if (idx < outs.length) {
        stackIdx.set(cur, idx + 1);
        const nxt = outs[idx]!;
        const c = color.get(nxt) ?? 0;
        if (c === 0) {
          color.set(nxt, 1);
          stack.push(nxt);
          path.push(nxt);
          stackIdx.set(nxt, 0);
        } else if (c === 1) {
          const at = path.lastIndexOf(nxt);
          cycleMessage =
            'edges form an unconditional cycle without an exit: ' +
            [...path.slice(at), nxt].join(' -> ') +
            ' (add a GATE or ON_TIMEOUT exit)';
          break;
        }
      } else {
        stack.pop();
        color.set(cur, 2);
        path.pop();
      }
    }
    if (cycleMessage) break;
  }
  if (cycleMessage) err(errors, cycleMessage, 'edges');

  // ---- reachability warnings -------------------------------------------
  if (typeof entry === 'string' && nodeIds.has(entry)) {
    const reachable = new Set<string>([entry]);
    const queue = [entry];
    for (let qi = 0; qi < queue.length; qi++) {
      const cur = queue[qi]!;
      for (const raw of edges) {
        if (!isObject(raw)) continue;
        const from = (raw as Record<string, unknown>).from;
        const to = (raw as Record<string, unknown>).to;
        if (from === cur && typeof to === 'string' && nodeIds.has(to) && !reachable.has(to)) {
          reachable.add(to);
          queue.push(to);
        }
      }
    }
    for (const id of nodeIds) {
      if (!reachable.has(id)) warn(warnings, `node '${id}' is unreachable from entry`, 'nodes', { nodeId: id });
    }
  }

  return { ok: errors.length === 0, errors, warnings, actions };
}

/** Convenience for tests / callers that only need a boolean. */
export function isValidProgram(input: unknown, registry: unknown): boolean {
  return validateProgram(input, registry).ok;
}

type _Unused = ArgValue;
