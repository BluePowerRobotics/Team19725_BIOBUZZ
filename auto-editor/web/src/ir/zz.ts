/**
 * Port of `ParamSpec.ZZ` / `ParamSpec.normalizeJson` from ParamSpec.java.
 * Integer arguments are represented as decimal strings in AutoProgram IR.
 */
import { MAX_SAFE_MAGNITUDE } from './constants';
import type { ParamType, ParamValue } from './types';

/** Matches `-?(0|[1-9][0-9]*)` without leading zeros (except "0"). */
export const ZZ_PATTERN = /^-?(?:0|[1-9][0-9]*)$/;

export function isZz(value: string): boolean {
  return ZZ_PATTERN.test(value);
}

/** Canonicalise a ZZ string; returns null when malformed or beyond safe range. */
export function normalizeZz(value: string): string | null {
  if (!isZz(value)) return null;
  let n: bigint;
  try {
    n = BigInt(value);
  } catch {
    return null;
  }
  const max = BigInt(MAX_SAFE_MAGNITUDE);
  if (n < -max || n > max) return null;
  return n.toString();
}

/**
 * Normalise an integer JSON value exactly like ParamSpec: it must be a finite
 * integral number with magnitude <= 9e15 and becomes a canonical string.
 */
export function normalizeIntegerJson(value: unknown): string | null {
  if (typeof value !== 'number' || !Number.isFinite(value)) return null;
  if (!Number.isInteger(value)) return null;
  if (Math.abs(value) > MAX_SAFE_MAGNITUDE) return null;
  return Object.is(value, -0) ? '0' : String(value);
}

/** Compare two ZZ strings numerically. */
export function zzCompare(a: string, b: string): number {
  const x = BigInt(a);
  const y = BigInt(b);
  return x < y ? -1 : x > y ? 1 : 0;
}

/** ParamSpec.normalizeRange check for integer bounds (returns an error string or null). */
export function checkZzRange(value: string, min?: number | null, max?: number | null): string | null {
  if (min != null) {
    const minZz = normalizeIntegerJson(min);
    if (minZz != null && zzCompare(value, minZz) < 0) return `value ${value} is below min ${min}`;
  }
  if (max != null) {
    const maxZz = normalizeIntegerJson(max);
    if (maxZz != null && zzCompare(value, maxZz) > 0) return `value ${value} is above max ${max}`;
  }
  return null;
}

/**
 * Normalise a literal argument for a parameter type. Returned `ok:false`
 * carries the Java-style reason; integer values come back as canonical strings.
 */
export type NormalizedValue = { ok: true; value: ParamValue } | { ok: false; error: string; code: string };

export function normalizeLiteral(type: ParamType, raw: unknown, options?: string[] | null): NormalizedValue {
  switch (type) {
    case 'number': {
      if (typeof raw === 'boolean' || typeof raw !== 'number' || !Number.isFinite(raw)) {
        return { ok: false, code: 'ARG_TYPE', error: 'expected a finite number' };
      }
      return { ok: true, value: raw };
    }
    case 'integer': {
      if (typeof raw === 'boolean' || typeof raw !== 'number' || !Number.isFinite(raw)) {
        return { ok: false, code: 'ARG_TYPE', error: 'expected a finite integer' };
      }
      if (!Number.isInteger(raw)) {
        return { ok: false, code: 'ARG_TYPE', error: 'expected an integer' };
      }
      if (Math.abs(raw) > MAX_SAFE_MAGNITUDE) {
        return { ok: false, code: 'ARG_TYPE', error: 'integer is outside the safe range' };
      }
      return { ok: true, value: raw === 0 ? 0 : raw };
    }
    case 'boolean': {
      if (typeof raw !== 'boolean') {
        return { ok: false, code: 'ARG_TYPE', error: 'expected a boolean' };
      }
      return { ok: true, value: raw };
    }
    case 'string': {
      if (typeof raw !== 'string') {
        return { ok: false, code: 'ARG_TYPE', error: 'expected a string' };
      }
      return { ok: true, value: raw };
    }
    case 'enum': {
      if (typeof raw !== 'string') {
        return { ok: false, code: 'ARG_TYPE', error: 'expected a string enum value' };
      }
      if (options && options.length > 0 && !options.includes(raw)) {
        return { ok: false, code: 'ARG_ENUM', error: `value '${raw}' is not one of the allowed options` };
      }
      return { ok: true, value: raw };
    }
  }
}

/**
 * Validate an integer string argument. Backend accepts integer strings in
 * program JSON (they are normalised through ZZ on parse), so `"12"` is valid
 * as well as the integer `12`.
 */
export function normalizeIntegerArg(raw: unknown): NormalizedValue {
  if (typeof raw === 'number') return normalizeLiteral('integer', raw);
  if (typeof raw === 'string') {
    if (!isZz(raw)) return { ok: false, code: 'ARG_TYPE', error: 'expected an integer' };
    const normalized = normalizeZz(raw);
    if (normalized == null) {
      return { ok: false, code: 'ARG_TYPE', error: 'integer is outside the safe range' };
    }
    return { ok: true, value: normalized };
  }
  return { ok: false, code: 'ARG_TYPE', error: 'expected an integer' };
}
