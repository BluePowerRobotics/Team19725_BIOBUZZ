import { describe, expect, it } from 'vitest';
import { BUILTIN_REGISTRY, StudioStore } from './StudioStore';
import { SAMPLE_PATH } from '../transport/seed';
import type { PpDoc } from '../ir/types';

function clone<T>(value: T): T {
  return JSON.parse(JSON.stringify(value)) as T;
}

async function waitFor(check: () => boolean, timeoutMs = 1000): Promise<void> {
  const start = Date.now();
  while (Date.now() - start < timeoutMs) {
    if (check()) return;
    await new Promise((resolve) => setTimeout(resolve, 5));
  }
  throw new Error('waitFor timed out');
}

describe('StudioStore', () => {
  it('connects to the mock and auto-loads the demo program', async () => {
    const store = new StudioStore({ initialKind: 'mock' });
    try {
      await store.connectMock();
      await waitFor(() => store.getSnapshot().activeName === 'demo' && store.getSnapshot().program.nodes.length > 0);
      const state = store.getSnapshot();
      expect(state.status).toBe('online');
      expect(state.registry).toEqual(BUILTIN_REGISTRY);
      expect(state.program.schema).toBe('team19725.auto-program.v1');
      expect(state.validation.ok).toBe(true);
    } finally {
      store.dispose();
    }
  });

  it('keeps the edited draft and selection when reconnecting/switching transport', async () => {
    const store = new StudioStore({ initialKind: 'mock' });
    try {
      await store.connectMock();
      await waitFor(() => store.getSnapshot().activeName === 'demo');
      store.selectNode('intake');
      store.updateNodeArg('intake', 'seconds', 2.5);
      const before = JSON.stringify(store.getSnapshot().program);
      expect(store.getSnapshot().dirty).toBe(true);

      // Reconnect to the mock again; the welcome must not reload the demo over
      // the user's draft, and the selection must survive.
      await store.connectMock();
      expect(JSON.stringify(store.getSnapshot().program)).toBe(before);
      expect(store.getSnapshot().selectedNodeId).toBe('intake');
      expect(store.getSnapshot().program.nodes.find((n) => n.id === 'intake')?.args.seconds).toBe(2.5);

      store.disconnect();
      expect(store.getSnapshot().status).toBe('disconnected');
      expect(JSON.stringify(store.getSnapshot().program)).toBe(before);
    } finally {
      store.dispose();
    }
  });

  it('updates the selected path when the visualizer exports an edited copy', async () => {
    const store = new StudioStore({ initialKind: 'mock' });
    try {
      await store.connectMock();
      await waitFor(() => store.getSnapshot().activeName === 'demo');
      expect(store.getSnapshot().selectedPathId).toBe('demo-path');

      const edited = clone(SAMPLE_PATH) as PpDoc;
      edited.lines![0]!.endPoint!.x = 99;
      const id = store.importPathFromVisualizer(edited);
      expect(id).toBe('demo-path');
      const paths = store.getSnapshot().program.paths;
      expect(Object.keys(paths)).toEqual(['demo-path']);
      expect(paths['demo-path']?.lines?.[0]?.endPoint?.x).toBe(99);
      expect(store.getSnapshot().error).toBeNull();
    } finally {
      store.dispose();
    }
  });

  it('refuses to save or run an invalid program locally', async () => {
    const store = new StudioStore({ initialKind: 'mock' });
    try {
      await store.connectMock();
      await waitFor(() => store.getSnapshot().activeName === 'demo');
      store.setEntry('ghost');
      expect(store.getSnapshot().validation.ok).toBe(false);
      await expect(store.saveProgram()).resolves.toBe(false);
      await expect(store.runProgram()).resolves.toBe(false);
      expect(store.getSnapshot().error).toContain('校验');
    } finally {
      store.dispose();
    }
  });
});
