import { describe, expect, it } from 'vitest';
import { RuntimeParamsMachine } from './params';
import { sampleProgram } from '../transport/seed';

describe('RuntimeParams apply timing', () => {
  it('applies live immediately, queues nextNode and restart values', () => {
    const machine = new RuntimeParamsMachine(sampleProgram());
    expect(machine.currentValue('eat_seconds')).toBe(1.5);
    expect(machine.currentValue('speed')).toBe(40);
    expect(machine.currentValue('shots')).toBe(4);

    machine.set('eat_seconds', 2.5);
    expect(machine.currentValue('eat_seconds')).toBe(2.5);

    machine.set('speed', 55);
    expect(machine.currentValue('speed')).toBe(40);
    expect(machine.status().params?.find((p) => p.name === 'speed')).toMatchObject({
      state: 'pending',
      value: 40,
      pending: 55,
    });

    machine.set('shots', 6);
    expect(machine.currentValue('shots')).toBe(4);
    expect(machine.needsRestart()).toBe(true);
    let status = machine.status();
    expect(status.restartRequired).toBe(true);
    expect(status.params?.find((p) => p.name === 'shots')).toMatchObject({
      state: 'needsRestart',
      value: 4,
      pending: 6,
    });

    // A node boundary promotes nextNode but not restart values.
    machine.beginNode();
    expect(machine.currentValue('speed')).toBe(55);
    expect(machine.currentValue('shots')).toBe(4);
    expect(machine.snapshotValues().speed).toBe(55);
    status = machine.status();
    expect(status.params?.find((p) => p.name === 'speed')?.state).toBe('applied');
    expect(status.params?.find((p) => p.name === 'shots')?.state).toBe('needsRestart');

    // Restart promotes the remaining value.
    machine.restart();
    expect(machine.currentValue('shots')).toBe(6);
    expect(machine.needsRestart()).toBe(false);
    expect(machine.status().restartRequired).toBe(false);
  });

  it('keeps the old value and throws on invalid updates', () => {
    const machine = new RuntimeParamsMachine(sampleProgram());
    expect(() => machine.set('eat_seconds', 1000)).toThrow('above max');
    expect(machine.currentValue('eat_seconds')).toBe(1.5);
    expect(() => machine.set('speed', 'fast')).toThrow('expected a number');
    expect(machine.currentValue('speed')).toBe(40);
    expect(() => machine.set('ghost', 1)).toThrow("unknown parameter 'ghost'");
  });

  it('accepts run overrides and snapshots frozen values', () => {
    const machine = new RuntimeParamsMachine(sampleProgram(), { speed: 60, eat_seconds: 2 });
    // nextNode overrides stay queued until the runner starts/restarts.
    expect(machine.currentValue('speed')).toBe(40);
    expect(machine.currentValue('eat_seconds')).toBe(2);
    machine.restart();
    machine.beginNode();
    expect(machine.currentValue('speed')).toBe(60);
    expect(machine.snapshotValues()).toMatchObject({ speed: 60, eat_seconds: 2, shots: 4 });
  });
});
