import { describe, expect, it } from 'vitest';
import { SCHEMA } from './constants';
import { normalizeParamValue, parseParamSpec, paramSpecToJson } from './paramSpec';
import type { ParamSpec, ProgramDoc } from './types';
import { validateProgram } from './validator';
import { BUILTIN_REGISTRY } from '../transport/mockRegistry';
import { SAMPLE_PROGRAM_NAME, sampleProgram } from '../transport/seed';

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

function messages(program: ProgramDoc, action = 'unknown'): string[] {
  return validateProgram(program, BUILTIN_REGISTRY).errors.map((issue) => issue.message);
}

describe('AutoProgram IR serialization', () => {
  it('round-trips through .autoprogram.json without losing fields', () => {
    const program = sampleProgram('round-trip');
    const text = JSON.stringify(program);
    const parsed = JSON.parse(text) as ProgramDoc;
    expect(parsed).toEqual(program);
    expect(parsed.schema).toBe(SCHEMA);
    expect(parsed.name).toBe('round-trip');
    expect(parsed.paths['demo-path']).toBeDefined();
    expect(parsed.nodes.find((node) => node.id === 'follow')?.startMs).toBe(1500);
    expect(validateProgram(parsed, BUILTIN_REGISTRY).ok).toBe(true);
  });

  it('keeps the seeded sample valid against the mirrored registry', () => {
    const result = validateProgram(sampleProgram(), BUILTIN_REGISTRY);
    expect(result.ok).toBe(true);
    expect(SAMPLE_PROGRAM_NAME).toBe('demo');
    expect(result.actions.get('motion.followPath')?.params.some((p) => p.ref === 'path')).toBe(true);
  });
});

describe('ProgramParser validation mirror', () => {
  it('rejects missing entry and unknown node references', () => {
    const program = sampleProgram();
    program.entry = 'missing';
    expect(messages(program).some((m) => m.includes("entry references unknown node 'missing'"))).toBe(true);
  });

  it('rejects unknown actions and out-of-range arguments', () => {
    const unknown = sampleProgram();
    unknown.nodes[0]!.action = 'does.not.exist';
    expect(messages(unknown).some((m) => m.includes("unknown action 'does.not.exist'"))).toBe(true);

    const badArg = sampleProgram();
    badArg.nodes[0]!.args = { seconds: 999 };
    expect(messages(badArg).some((m) => m.includes('above max'))).toBe(true);
  });

  it('rejects invalid node timeout and timeline window', () => {
    const timeout = sampleProgram();
    timeout.nodes[0]!.timeoutMs = 0;
    expect(messages(timeout).some((m) => m.includes('timeoutMs must be a positive integer'))).toBe(true);

    const window = sampleProgram();
    window.nodes[1]!.startMs = 500;
    window.nodes[1]!.endMs = 500;
    expect(messages(window).some((m) => m.includes('endMs must be greater than startMs'))).toBe(true);
  });

  it('requires GATE edges to carry a boolean expression and forbids expr elsewhere', () => {
    const gate = sampleProgram();
    gate.edges[0] = { from: 'intake', to: 'follow', when: 'GATE', expr: 'speed > 10' };
    expect(validateProgram(gate, BUILTIN_REGISTRY).ok).toBe(true);

    const noExpr = sampleProgram();
    noExpr.edges[0] = { from: 'intake', to: 'follow', when: 'GATE' };
    expect(messages(noExpr).some((m) => m.includes('GATE edge requires a non-empty'))).toBe(true);

    const wrongType = sampleProgram();
    wrongType.edges[0] = { from: 'intake', to: 'follow', when: 'GATE', expr: 'speed + 1' };
    expect(messages(wrongType).some((m) => m.includes('gate expression must be boolean'))).toBe(true);

    const stray = sampleProgram();
    stray.edges[0] = { from: 'intake', to: 'follow', when: 'ON_DONE', expr: 'speed > 1' };
    expect(messages(stray).some((m) => m.includes("'expr' is only allowed on GATE edges"))).toBe(true);
  });

  it('rejects unconditional cycles with a readable path', () => {
    const program = sampleProgram();
    program.edges.push({ from: 'stop', to: 'intake', when: 'ON_DONE' });
    const result = validateProgram(program, BUILTIN_REGISTRY);
    expect(result.ok).toBe(false);
    expect(result.errors.some((e) => e.message.includes('unconditional cycle'))).toBe(true);
  });

  it('reports unreachable nodes as warnings, not errors', () => {
    const program = sampleProgram();
    program.nodes.push({ id: 'orphan', action: 'wait', args: { seconds: 1 } });
    const result = validateProgram(program, BUILTIN_REGISTRY);
    expect(result.ok).toBe(true);
    expect(result.warnings.some((w) => w.message.includes("'orphan' is unreachable"))).toBe(true);
  });

  it('rejects unknown parameter references in args, gates and paramValues', () => {
    const ref = sampleProgram();
    ref.nodes[0]!.args = { seconds: { $param: 'not_declared' } };
    expect(messages(ref).some((m) => m.includes("undeclared parameter 'not_declared'"))).toBe(true);

    const gate = sampleProgram();
    gate.edges[0] = { from: 'intake', to: 'follow', when: 'GATE', expr: 'ghost > 1' };
    expect(messages(gate).some((m) => m.includes("unknown parameter 'ghost'"))).toBe(true);

    const values = sampleProgram();
    values.paramValues.ghost = 1;
    expect(messages(values).some((m) => m.includes("paramValues references undeclared parameter 'ghost'"))).toBe(true);
  });
});

describe('ParamSpec model', () => {
  const numberSpec: ParamSpec = {
    name: 'speed',
    type: 'number',
    default: 40,
    min: 5,
    max: 80,
    step: 0.5,
    unit: 'in/s',
    apply: 'nextNode',
    description: '驱动速度',
  };

  it('normalizes/validates values by type', () => {
    expect(normalizeParamValue(numberSpec, 42.5)).toBe(42.5);
    expect(() => normalizeParamValue(numberSpec, 4)).toThrow('below min');
    expect(() => normalizeParamValue(numberSpec, 81)).toThrow('above max');
    expect(() => normalizeParamValue(numberSpec, '40')).toThrow('expected a number');

    const intSpec: ParamSpec = { name: 'shots', type: 'integer', default: 4, min: 1, max: 10, apply: 'restart' };
    expect(normalizeParamValue(intSpec, 6)).toBe(6);
    expect(() => normalizeParamValue(intSpec, 2.5)).toThrow('expected an integer');
    expect(() => normalizeParamValue(intSpec, 11)).toThrow('above max');
  });

  it('parses enum and rejects missing options / wrong default', () => {
    const parsed = parseParamSpec({
      name: 'mode',
      type: 'enum',
      default: 'fast',
      options: ['slow', 'fast'],
      apply: 'live',
    });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) {
      expect(parsed.spec.options).toEqual(['slow', 'fast']);
      expect(parsed.spec.ref).toBe('none');
    }

    expect(parseParamSpec({ name: 'mode', type: 'enum', default: 'fast', apply: 'live' }).ok).toBe(false);
    expect(
      parseParamSpec({ name: 'mode', type: 'enum', default: 'other', options: ['slow'], apply: 'live' }).ok,
    ).toBe(false);
  });

  it('rejects integer defaults outside the safe magnitude', () => {
    const parsed = parseParamSpec({ name: 'big', type: 'integer', default: 1e16, apply: 'live' });
    expect(parsed.ok).toBe(false);
  });

  it('serializes only meaningful JSON fields', () => {
    expect(paramSpecToJson({ ...numberSpec, min: null, max: 80, step: null, options: null, ref: 'none' })).toEqual({
      name: 'speed',
      type: 'number',
      default: 40,
      apply: 'nextNode',
      max: 80,
      unit: 'in/s',
      description: '驱动速度',
    });
  });
});
