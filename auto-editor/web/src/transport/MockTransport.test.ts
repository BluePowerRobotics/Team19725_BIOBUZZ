import { describe, expect, it } from 'vitest';
import { MockTransport, type StorageLike } from './MockTransport';
import { BUILTIN_REGISTRY } from './mockRegistry';
import { SAMPLE_PROGRAM_NAME, sampleProgram } from './seed';
import type {
  JavaSourcePayload,
  ParamsStatePayload,
  PickPose,
  ProgramListPayload,
  ProgramLoadedPayload,
  ProgramSavePayload,
  RunnerStatus,
  Telemetry,
  WelcomePayload,
} from '../ir/types';

class MemoryStorage implements StorageLike {
  private values = new Map<string, string>();
  getItem(key: string): string | null {
    return this.values.get(key) ?? null;
  }
  setItem(key: string, value: string): void {
    this.values.set(key, value);
  }
  removeItem(key: string): void {
    this.values.delete(key);
  }
}

function delay(ms: number): Promise<void> {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

async function waitFor(check: () => Promise<boolean>, timeoutMs = 2000): Promise<void> {
  const start = Date.now();
  while (Date.now() - start < timeoutMs) {
    if (await check()) return;
    await delay(10);
  }
  throw new Error('waitFor timed out');
}

describe('MockTransport CRUD / persistence', () => {
  it('seeds the demo program and persists saves to localStorage-like storage', async () => {
    const storage = new MemoryStorage();
    const mock = new MockTransport({ storage, nodeMs: 1 });
    try {
      const welcome = await mock.connect();
      expect(welcome.hostActive).toBe(true);
      expect(welcome.registry).toEqual(expect.arrayContaining([
        expect.objectContaining({ id: 'motion.followPath' }),
      ]));
      expect(welcome.programs).toContain(SAMPLE_PROGRAM_NAME);

      const list = await mock.request<ProgramListPayload>('program.list');
      expect(list.programs).toContain(SAMPLE_PROGRAM_NAME);

      const registry = await mock.request<{ actions: unknown[] }>('registry.get');
      expect(registry.actions).toHaveLength(BUILTIN_REGISTRY.length);

      const loaded = await mock.request<ProgramLoadedPayload>('program.load', { name: SAMPLE_PROGRAM_NAME });
      expect(loaded.name).toBe(SAMPLE_PROGRAM_NAME);
      expect(loaded.program.nodes.length).toBeGreaterThan(0);

      const program = sampleProgram('saved-copy');
      const saved = await mock.request<ProgramSavePayload>('program.save', { name: 'saved-copy', program });
      expect(saved.name).toBe('saved-copy');
      expect(saved.program.name).toBe('saved-copy');
      expect(storage.getItem('auto-studio:mock:v2')).toContain('saved-copy');

      const reloaded = await mock.request<ProgramLoadedPayload>('program.load', { name: 'saved-copy' });
      expect(reloaded.program).toEqual(program);

      const deleted = await mock.request<{ name: string }>('program.delete', { name: 'saved-copy' });
      expect(deleted.name).toBe('saved-copy');
      await expect(mock.request('program.load', { name: 'saved-copy' })).rejects.toMatchObject({ code: 'NOT_FOUND' });
      await expect(mock.request('program.delete', { name: 'saved-copy' })).rejects.toMatchObject({ code: 'NOT_FOUND' });

      const second = new MockTransport({ storage, nodeMs: 1 });
      try {
        await second.connect();
        const listAgain = await second.request<ProgramListPayload>('program.list');
        expect(listAgain.programs).toContain(SAMPLE_PROGRAM_NAME);
        expect(listAgain.programs).not.toContain('saved-copy');
      } finally {
        second.dispose();
      }
    } finally {
      mock.dispose();
    }
  });

  it('rejects invalid programs with PROGRAM_INVALID and missing programs with NOT_FOUND', async () => {
    const mock = new MockTransport({ storage: null, nodeMs: 1 });
    try {
      await mock.connect();
      const invalid = sampleProgram();
      invalid.entry = 'missing';
      await expect(
        mock.request('program.save', { name: 'invalid', program: invalid }),
      ).rejects.toMatchObject({ code: 'PROGRAM_INVALID' });

      await expect(mock.request('program.load', { name: 'missing' })).rejects.toMatchObject({ code: 'NOT_FOUND' });
      await expect(mock.request('program.save', { name: 'bad name!', program: sampleProgram() })).rejects.toMatchObject({
        code: 'BAD_REQUEST',
      });
      await expect(mock.request('unknown.type')).rejects.toMatchObject({ code: 'UNKNOWN_TYPE' });
    } finally {
      mock.dispose();
    }
  });
});

describe('MockTransport run/params/pick/export', () => {
  it('simulates a run to completion and streams telemetry/state', async () => {
    const mock = new MockTransport({ storage: null, nodeMs: 3 });
    const states: RunnerStatus[] = [];
    const telemetry: Telemetry[] = [];
    mock.on('programState', (state) => states.push(state));
    mock.on('telemetry', (event) => telemetry.push(event));
    try {
      await mock.connect();
      const started = await mock.request<RunnerStatus>('program.run', { program: sampleProgram('fast') });
      expect(started.state).toBe('RUNNING');
      expect(started.node).toBe('intake');

      await waitFor(async () => {
        const state = await mock.request<RunnerStatus>('program.state');
        return state.state === 'DONE';
      });
      const finalState = await mock.request<RunnerStatus>('program.state');
      expect(finalState.state).toBe('DONE');
      expect(finalState.node).toBeNull();
      expect(finalState.lastNode).toBe('stop');
      expect(states.some((s) => s.state === 'RUNNING')).toBe(true);
      expect(states.some((s) => s.state === 'DONE')).toBe(true);
      expect(telemetry.length).toBeGreaterThan(0);
      expect(telemetry[telemetry.length - 1]?.state).toBe('DONE');

      await expect(mock.request('program.run', { name: 'nope' })).rejects.toMatchObject({ code: 'NOT_FOUND' });
    } finally {
      mock.dispose();
    }
  });

  it('reports applied/pending/needsRestart and keeps old values on invalid sets', async () => {
    const mock = new MockTransport({ storage: null, nodeMs: 1000 });
    const paramEvents: ParamsStatePayload[] = [];
    mock.on('paramsState', (event) => paramEvents.push(event));
    try {
      await mock.connect();
      await mock.request('program.run', { program: sampleProgram('params') });

      let state = await mock.request<ParamsStatePayload>('params.set', { name: 'eat_seconds', value: 2.5 });
      expect(state.params?.find((p) => p.name === 'eat_seconds')).toMatchObject({
        state: 'applied',
        value: 2.5,
      });

      state = await mock.request<ParamsStatePayload>('params.set', { name: 'speed', value: 55 });
      expect(state.params?.find((p) => p.name === 'speed')).toMatchObject({
        state: 'pending',
        value: 40,
        pending: 55,
      });

      state = await mock.request<ParamsStatePayload>('params.set', { name: 'shots', value: 6 });
      expect(state.restartRequired).toBe(true);
      expect(state.params?.find((p) => p.name === 'shots')).toMatchObject({
        state: 'needsRestart',
        value: 4,
        pending: 6,
      });

      await expect(mock.request('params.set', { name: 'speed', value: 1000 })).rejects.toMatchObject({
        code: 'PARAM_INVALID',
      });
      const after = await mock.request<ParamsStatePayload>('params.state');
      expect(after.params?.find((p) => p.name === 'speed')).toMatchObject({ value: 40, pending: 55 });

      const multi = await mock.request<ParamsStatePayload>('params.set', { values: { eat_seconds: 2, speed: 50 } });
      expect(multi.params?.find((p) => p.name === 'eat_seconds')?.value).toBe(2);
      expect(paramEvents.length).toBeGreaterThanOrEqual(4);

      // 0.5s timer is still pending; manual stop works.
      const stopped = await mock.request<RunnerStatus>('program.stop');
      expect(stopped.state).toBe('STOPPED');
    } finally {
      mock.dispose();
    }
  });

  it('tracks pick state, confirmation and recorded pose', async () => {
    const mock = new MockTransport({ storage: null, nodeMs: 10 });
    const poses: Array<PickPose | null> = [];
    mock.on('pickState', (pose) => poses.push(pose));
    try {
      await mock.connect();
      const before = await mock.request<{ pose: PickPose | null; valid: boolean; confirmed: boolean }>('pick.state');
      expect(before.pose).toBeNull();
      expect(before.valid).toBe(false);

      const recorded = await mock.request<{ pose: PickPose }>('pick.record');
      expect(recorded.pose).toMatchObject({ x: 12, y: 6, headingDeg: 45 });

      const after = await mock.request<{ pose: PickPose | null; valid: boolean; confirmed: boolean; active: boolean }>(
        'pick.state',
      );
      expect(after.pose).toEqual(recorded.pose);
      expect(after.valid).toBe(true);
      expect(after.confirmed).toBe(true);
      expect(after.active).toBe(true);
      expect(poses.length).toBeGreaterThanOrEqual(2);
    } finally {
      mock.dispose();
    }
  });

  it('exports Java with the selected class name and package', async () => {
    const mock = new MockTransport({ storage: null, nodeMs: 5 });
    try {
      await mock.connect();
      const program = sampleProgram('export-me');
      const java = await mock.request<JavaSourcePayload>('program.export', {
        program,
        packageName: 'org.example.auto',
        className: 'MyAuto',
      });
      expect(java.packageName).toBe('org.example.auto');
      expect(java.className).toBe('MyAuto');
      expect(java.fileName).toBe('MyAuto.java');
      expect(java.source).toContain('package org.example.auto;');
      expect(java.source).toContain('public class MyAuto extends OpMode');
      expect(java.source).toContain('@Autonomous(name = "Auto Studio - export-me"');
      expect(java.source).toContain('PROGRAM_JSON');

      const invalid = sampleProgram('bad-export');
      invalid.entry = 'missing';
      await expect(mock.request('program.export', { program: invalid })).rejects.toMatchObject({
        code: 'PROGRAM_INVALID',
      });
    } finally {
      mock.dispose();
    }
  });

  it('reports HOST_INACTIVE and rejects host commands while offline', async () => {
    const mock = new MockTransport({ storage: null, hostActive: false, nodeMs: 5 });
    try {
      await expect(mock.request('program.list')).rejects.toMatchObject({ code: 'DISCONNECTED' });
      const welcome = await mock.connect();
      expect(welcome.hostActive).toBe(false);
      await expect(mock.request('program.list')).resolves.toBeTruthy();
      await expect(mock.request('program.run', { program: sampleProgram() })).rejects.toMatchObject({
        code: 'HOST_INACTIVE',
      });
      await expect(mock.request('program.stop')).rejects.toMatchObject({ code: 'HOST_INACTIVE' });
      mock.disconnect();
      await expect(mock.request('program.list')).rejects.toMatchObject({ code: 'DISCONNECTED' });
    } finally {
      mock.dispose();
    }
  });
});
