import { afterEach, describe, expect, it, vi } from 'vitest';
import {
  decodeServerFrame,
  encodeHeartbeatFrame,
  encodeRequestFrame,
  encodeSubscribeFrame,
  normalizeWsUrl,
  parseWsParam,
} from './protocol';
import { RobotTransport, type WebSocketLike } from './RobotTransport';

describe('AutoEditor WS frame codec', () => {
  it('encodes the mandatory subscribeToNamespace frame', () => {
    expect(JSON.parse(encodeSubscribeFrame())).toEqual({
      namespace: 'system',
      type: 'subscribeToNamespace',
      payload: 'auto-editor',
    });
  });

  it('encodes business requests with rid and nested payload', () => {
    const frame = JSON.parse(encodeRequestFrame('program.save', { name: 'demo', program: { x: 1 } }, 'r1-abc'));
    expect(frame.namespace).toBe('auto-editor');
    expect(frame.type).toBe('program.save');
    expect(typeof frame.payload).toBe('string');
    const inner = JSON.parse(frame.payload);
    expect(inner.rid).toBe('r1-abc');
    expect(inner.payload).toEqual({ apiVersion: 1, name: 'demo', program: { x: 1 } });
  });

  it('encodes the uncorrelated pick.heartbeat frame', () => {
    const frame = JSON.parse(encodeHeartbeatFrame());
    expect(frame.type).toBe('pick.heartbeat');
    const inner = JSON.parse(frame.payload);
    expect(inner.rid).toBeUndefined();
    expect(inner.payload).toEqual({ apiVersion: 1 });
  });

  it('decodes success replies, broadcasts and errors', () => {
    const reply = decodeServerFrame(
      JSON.stringify({
        namespace: 'auto-editor',
        type: 'program.list',
        payload: JSON.stringify({ rid: 'r7', type: 'program.list', payload: { apiVersion: 1, programs: ['a', 'b'] } }),
      }),
    );
    expect(reply.type).toBe('program.list');
    expect(reply.rid).toBe('r7');
    expect(reply.payload.programs).toEqual(['a', 'b']);
    expect(reply.error).toBeUndefined();

    const broadcast = decodeServerFrame(
      JSON.stringify({
        namespace: 'auto-editor',
        type: 'pick.state',
        payload: JSON.stringify({
          rid: null,
          type: 'pick.state',
          payload: { apiVersion: 1, pose: { x: 1, y: 2, headingDeg: 3 }, valid: true },
        }),
      }),
    );
    expect(broadcast.rid).toBeNull();
    expect(broadcast.payload.pose).toEqual({ x: 1, y: 2, headingDeg: 3 });
    expect(broadcast.payload.valid).toBe(true);

    const error = decodeServerFrame(
      JSON.stringify({
        namespace: 'auto-editor',
        type: 'error',
        payload: JSON.stringify({ rid: 'r8', type: 'error', payload: { apiVersion: 1, code: 'HOST_INACTIVE', message: 'no host' } }),
      }),
    );
    expect(error.rid).toBe('r8');
    expect(error.error).toEqual({ code: 'HOST_INACTIVE', message: 'no host' });
  });

  it('rejects malformed frames', () => {
    expect(() => decodeServerFrame('not json')).toThrow('invalid server frame JSON');
    expect(() => decodeServerFrame('[]')).toThrow('server frame must be a JSON object');
  });

  it('parses ?ws= overrides and normalizes host/port input', () => {
    expect(parseWsParam('?ws=10.0.0.2')).toBe('10.0.0.2');
    expect(parseWsParam('?foo=1')).toBeNull();
    expect(normalizeWsUrl('10.0.0.2')).toBe('ws://10.0.0.2:8081');
    expect(normalizeWsUrl('10.0.0.2:9001')).toBe('ws://10.0.0.2:9001');
    expect(normalizeWsUrl('http://10.0.0.2')).toBe('ws://10.0.0.2');
  });
});

class FakeSocket implements WebSocketLike {
  readyState = 0;
  onopen: ((event: Event) => void) | null = null;
  onclose: ((event: CloseEvent) => void) | null = null;
  onerror: ((event: Event) => void) | null = null;
  onmessage: ((event: MessageEvent) => void) | null = null;
  sent: string[] = [];
  closed = false;

  send(data: string): void {
    this.sent.push(data);
  }

  close(): void {
    this.closed = true;
    this.readyState = 3;
  }

  frame(type: string, rid: string | null, payload: Record<string, unknown>): void {
    this.onmessage?.({
      data: JSON.stringify({
        namespace: 'auto-editor',
        type,
        payload: JSON.stringify({ rid, type, payload: { apiVersion: 1, ...payload } }),
      }),
    } as MessageEvent);
  }
}

describe('RobotTransport handshake', () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it('subscribes on open, correlates a rid reply and starts pick.heartbeat', async () => {
    vi.useFakeTimers();
    const socket = new FakeSocket();
    const transport = new RobotTransport({
      url: '127.0.0.1:8081',
      reconnect: false,
      requestTimeoutMs: 500,
      webSocketFactory: () => socket,
    });
    try {
      const connected = transport.connect();
      socket.readyState = 1;
      socket.onopen?.(new Event('open'));
      expect(JSON.parse(socket.sent[0]!)).toEqual({
        namespace: 'system',
        type: 'subscribeToNamespace',
        payload: 'auto-editor',
      });

      socket.frame('welcome', null, {
        robot: 'Test Bot',
        hostActive: true,
        state: { state: 'IDLE' },
        programs: ['demo'],
        registry: [],
        pick: null,
      });
      const welcome = await connected;
      expect(welcome.robot).toBe('Test Bot');
      expect(transport.status).toBe('online');

      // Heartbeat is sent immediately on welcome and then every second.
      socket.sent.length = 0;
      await vi.advanceTimersByTimeAsync(2000);
      expect(socket.sent.filter((raw) => JSON.parse(raw).type === 'pick.heartbeat').length).toBeGreaterThanOrEqual(2);

      const pending = transport.request<{ programs: string[] }>('program.list', {});
      const requestFrame = JSON.parse(socket.sent[socket.sent.length - 1]!);
      expect(requestFrame.type).toBe('program.list');
      const inner = JSON.parse(requestFrame.payload);
      expect(typeof inner.rid).toBe('string');
      expect(inner.payload).toEqual({ apiVersion: 1 });
      socket.frame('program.list', inner.rid, { programs: ['demo'] });
      await expect(pending).resolves.toMatchObject({ programs: ['demo'] });

      // A request error with the same rid rejects the caller.
      const failing = transport.request('program.load', { name: 'missing' });
      const failFrame = JSON.parse(socket.sent[socket.sent.length - 1]!);
      const failInner = JSON.parse(failFrame.payload);
      socket.onmessage?.({
        data: JSON.stringify({
          namespace: 'auto-editor',
          type: 'error',
          payload: JSON.stringify({
            rid: failInner.rid,
            type: 'error',
            payload: { apiVersion: 1, code: 'NOT_FOUND', message: 'program not found: missing' },
          }),
        }),
      } as MessageEvent);
      await expect(failing).rejects.toMatchObject({ code: 'NOT_FOUND' });

      transport.disconnect();
      expect(socket.closed).toBe(true);
      expect(transport.status).toBe('disconnected');
    } finally {
      transport.dispose();
    }
  });
});
