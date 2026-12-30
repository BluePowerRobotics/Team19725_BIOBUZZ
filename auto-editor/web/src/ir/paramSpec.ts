/**
 * Port of `ParamSpec.parse` / `ParamSpec.normalize` from ParamSpec.java.
 * Values are kept as real JSON scalars (integers are JS numbers, matching the
 * Java `long` the backend stores).
 */
import {
  APPLY_MODES,
  MAX_SAFE_MAGNITUDE,
  PARAM_TYPES,
  REF_KINDS,
} from './constants';
import type { ApplyMode, ParamSpec, ParamType, ParamValue, RefKind } from './types';

export type ParamParse =
  | { ok: true; spec: ParamSpec }
  | { ok: false; error: string };

function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

function optNumber(map: Record<string, unknown>, key: string): number | null | string {
  const v = map[key];
  if (v === null || v === undefined) return null;
  if (typeof v !== 'number' || !Number.isFinite(v)) return `'${key}' must be a finite number`;
  return v;
}

export function normalizeParamValue(spec: Pick<ParamSpec, 'type' | 'min' | 'max' | 'options'>, raw: unknown): ParamValue {
  if (raw === null || raw === undefined) throw new Error('value is null');
  switch (spec.type) {
    case 'number': {
      if (typeof raw !== 'number' || !Number.isFinite(raw)) throw new Error('expected a number');
      checkRange(spec, raw);
      return raw;
    }
    case 'integer': {
      if (typeof raw !== 'number' || !Number.isFinite(raw)) throw new Error('expected an integer');
      if (!Number.isInteger(raw) || Math.abs(raw) > MAX_SAFE_MAGNITUDE) throw new Error('expected an integer');
      checkRange(spec, raw);
      return raw;
    }
    case 'boolean':
      if (typeof raw !== 'boolean') throw new Error('expected a boolean');
      return raw;
    case 'string':
      if (typeof raw !== 'string') throw new Error('expected a string');
      return raw;
    case 'enum': {
      if (typeof raw !== 'string') throw new Error('expected a string option');
      if (!spec.options || !spec.options.includes(raw)) {
        throw new Error(`value '${raw}' is not one of [${(spec.options ?? []).join(', ')}]`);
      }
      return raw;
    }
  }
}

function checkRange(spec: Pick<ParamSpec, 'min' | 'max'>, d: number): void {
  if (!Number.isFinite(d)) throw new Error('must be finite');
  if (spec.min != null && d < spec.min) throw new Error(`value ${d} is below min ${spec.min}`);
  if (spec.max != null && d > spec.max) throw new Error(`value ${d} is above max ${spec.max}`);
}

/**
 * Parse a parameter declaration. Unknown extra-ish fields are ignored (the
 * Java parser tolerates them); `type` and `apply` must be valid.
 */
export function parseParamSpec(raw: unknown, allowRef = true): ParamParse {
  if (!isObject(raw)) return { ok: false, error: 'param must be an object' };
  const name = raw.name;
  if (typeof name !== 'string' || name.trim().length === 0) {
    return { ok: false, error: 'param name must be a non-empty string' };
  }
  if (typeof raw.type !== 'string' || !(PARAM_TYPES as readonly string[]).includes(raw.type)) {
    return { ok: false, error: `param '${name}': unknown param type '${String(raw.type)}'` };
  }
  if (typeof raw.apply !== 'string' || !(APPLY_MODES as readonly string[]).includes(raw.apply)) {
    return { ok: false, error: `param '${name}': unknown apply mode '${String(raw.apply)}'` };
  }
  const type = raw.type as ParamType;
  const apply = raw.apply as ApplyMode;
  if (!Object.prototype.hasOwnProperty.call(raw, 'default')) {
    return { ok: false, error: `param '${name}' is missing default` };
  }
  const min = optNumber(raw, 'min');
  const max = optNumber(raw, 'max');
  const step = optNumber(raw, 'step');
  if (typeof min === 'string') return { ok: false, error: `param '${name}': ${min}` };
  if (typeof max === 'string') return { ok: false, error: `param '${name}': ${max}` };
  if (typeof step === 'string') return { ok: false, error: `param '${name}': ${step}` };
  if (min != null && max != null && min > max) return { ok: false, error: `param '${name}': min > max` };
  if (step != null && step <= 0) return { ok: false, error: `param '${name}': step must be positive` };
  const unit = typeof raw.unit === 'string' ? raw.unit : null;
  const description = typeof raw.description === 'string' ? raw.description : null;
  let options: string[] | null = null;
  if (raw.options != null) {
    if (!Array.isArray(raw.options)) return { ok: false, error: `param '${name}': options must be an array` };
    if (raw.options.some((o) => typeof o !== 'string')) {
      return { ok: false, error: `param '${name}': options must be strings` };
    }
    options = raw.options.slice() as string[];
  }
  if (type === 'enum' && (!options || options.length === 0)) {
    return { ok: false, error: `param '${name}': enum requires options` };
  }
  let ref: RefKind = 'none';
  if (allowRef && raw.ref != null) {
    if (typeof raw.ref !== 'string' || !(REF_KINDS as readonly string[]).includes(raw.ref) || raw.ref === 'none') {
      return { ok: false, error: `param '${name}': unknown ref '${String(raw.ref)}'` };
    }
    ref = raw.ref as RefKind;
  }
  const base = { type, min, max, step, options };
  let defaultValue: ParamValue;
  try {
    defaultValue = normalizeParamValue(base, raw.default);
  } catch (e) {
    return { ok: false, error: `param '${name}': default ${(e as Error).message}` };
  }
  return {
    ok: true,
    spec: {
      name,
      type,
      default: defaultValue,
      min,
      max,
      step,
      unit,
      options,
      apply,
      description,
      ref,
    },
  };
}

/** Strip helper keys and produce the JSON shape the Java parser normalizes. */
export function paramSpecToJson(spec: ParamSpec): ParamSpec {
  const out: ParamSpec = {
    name: spec.name,
    type: spec.type,
    default: spec.default,
    apply: spec.apply,
  };
  if (spec.min != null) out.min = spec.min;
  if (spec.max != null) out.max = spec.max;
  if (spec.step != null) out.step = spec.step;
  if (spec.unit != null && spec.unit !== '') out.unit = spec.unit;
  if (spec.options != null) out.options = spec.options;
  if (spec.description != null && spec.description !== '') out.description = spec.description;
  if (spec.ref && spec.ref !== 'none') out.ref = spec.ref;
  return out;
}
