/**
 * Live transport to the robot's AutoEditorServer (raw WebSocket on :8081).
 *
 * Handshake: TCP/WS open -> send subscribeToNamespace -> server pushes
 * `welcome`. Every business request gets a rid; replies and broadcasts are
 * decoded with the same envelope. On disconnect the transport goes offline,
 * rejects pending requests, and (unless manually disconnected) retries with
 * backoff. The UI keeps its draft IR across all of that.
 */
import {
  encodeHeartbeatFrame,
  encodeRequestFrame,
  encodeSubscribeFrame,
  decodeServerFrame,
  normalizeWsUrl,
  parseWsParam,
} from './protocol';
import {
  TransportError,
  type ConnectionStatus,
  type Transport,
  type TransportEvents,
  type TransportKind,
} from './types';
import type { JsonErrorPayload } from '../ir/types';

export interface WebSocketLike {
  onopen: ((event: Event) => void) | null;
  onclose: ((event: CloseEvent) => void) | null;
  onerror: ((event: Event) => void) | null;
  onmessage: ((event: MessageEvent) => void) | null;
  send(data: string): void;
  close(): void;
  readyState: number;
}

export interface RobotTransportOptions {
  url: string;
  /** Auto reconnect after unexpected close. Defaults to true. */
  reconnect?: boolean;
  reconnectBaseMs?: number;
  reconnectMaxMs?: number;
  requestTimeoutMs?: number;
  /** Injectable for tests; defaults to global WebSocket. */
  webSocketFactory?: (url: string) => WebSocketLike;
}

const DEFAULT_TIMEOUT_MS = 8000;

/** Response message type for a request type. */
export const RESPONSE_FOR: Record<string, string> = {
  hello: 'welcome',
  'registry.get': 'registry',
  'program.list': 'program.list',
  'program.load': 'program.loaded',
  'program.save': 'program.saved',
  'program.delete': 'program.deleted',
  'program.export': 'program.java',
  'pick.state': 'pick.state',
  'program.run': 'program.started',
  'program.stop': 'program.stopped',
  'program.state': 'program.state',
  'params.state': 'params.state',
  'params.set': 'params.state',
  'pick.record': 'pick.recorded',
  'pick.heartbeat': 'pick.ack',
};

interface Pending {
  type: string;
  resolve: (value: Record<string, unknown>) => void;
  reject: (reason: TransportError) => void;
  timer: ReturnType<typeof setTimeout>;
}

function defaultFactory(url: string): WebSocketLike {
  if (typeof WebSocket === 'undefined') throw new Error('WebSocket is not available in this environment');
  return new WebSocket(url) as unknown as WebSocketLike;
}

/** Build the default robot URL: `?ws=host[:port]`, otherwise `<hostname>:8081`. */
export function defaultRobotWsUrl(
  search: string = typeof location !== 'undefined' ? location.search : '',
  hostname: string = typeof location !== 'undefined' ? location.hostname : '127.0.0.1',
): string {
  const override = parseWsParam(search);
  return normalizeWsUrl(override ?? hostname);
}

export class RobotTransport implements Transport {
  readonly kind: TransportKind = 'robot';
  private currentStatus: ConnectionStatus = 'disconnected';
  private readonly listeners = new Map<keyof TransportEvents, Set<(payload: unknown) => void>>();
  private readonly url: string;
  private readonly autoReconnect: boolean;
  private readonly reconnectBaseMs: number;
  private readonly reconnectMaxMs: number;
  private readonly requestTimeoutMs: number;
  private readonly factory: (url: string) => WebSocketLike;
  private socket: WebSocketLike | null = null;
  private manualClose = false;
  private welcomeWaiters: Array<{ resolve: (w: TransportEvents['welcome']) => void; reject: (e: TransportError) => void }> = [];
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private reconnectAttempt = 0;
  private readonly pending = new Map<string, Pending>();
  private ridCounter = 0;
  private lastWelcome: TransportEvents['welcome'] | null = null;
  private everConnected = false;
  private heartbeatTimer: ReturnType<typeof setInterval> | null = null;

  constructor(options: RobotTransportOptions) {
    this.url = normalizeWsUrl(options.url);
    this.autoReconnect = options.reconnect ?? true;
    this.reconnectBaseMs = options.reconnectBaseMs ?? 700;
    this.reconnectMaxMs = options.reconnectMaxMs ?? 8000;
    this.requestTimeoutMs = options.requestTimeoutMs ?? DEFAULT_TIMEOUT_MS;
    this.factory = options.webSocketFactory ?? defaultFactory;
  }

  get status(): ConnectionStatus {
    return this.currentStatus;
  }

  get targetUrl(): string {
    return this.url;
  }

  private emit<K extends keyof TransportEvents>(event: K, payload: TransportEvents[K]): void {
    const handlers = this.listeners.get(event);
    if (!handlers) return;
    for (const handler of [...handlers]) {
      try {
        handler(payload);
      } catch (error) {
        console.error('RobotTransport listener failed', error);
      }
    }
  }

  on<K extends keyof TransportEvents>(event: K, handler: (payload: TransportEvents[K]) => void): () => void {
    let handlers = this.listeners.get(event);
    if (!handlers) {
      handlers = new Set();
      this.listeners.set(event, handlers);
    }
    handlers.add(handler as (payload: unknown) => void);
    return () => {
      handlers!.delete(handler as (payload: unknown) => void);
    };
  }

  private setStatus(status: ConnectionStatus): void {
    if (this.currentStatus === status) return;
    this.currentStatus = status;
    this.emit('status', status);
  }

  connect(): Promise<TransportEvents['welcome']> {
    this.manualClose = false;
    if (this.currentStatus === 'online' && this.lastWelcome) return Promise.resolve(this.lastWelcome);
    const promise = new Promise<TransportEvents['welcome']>((resolve, reject) => {
      this.welcomeWaiters.push({ resolve, reject });
    });
    if (!this.socket || this.socket.readyState === 3 || this.socket.readyState === 2) {
      this.openSocket();
    }
    return promise;
  }

  private openSocket(): void {
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    if (this.manualClose) return;
    // Tear down any half-open old socket first.
    if (this.socket) {
      try {
        this.socket.close();
      } catch {
        /* ignore */
      }
      this.socket = null;
    }
    this.setStatus('connecting');
    let ws: WebSocketLike;
    try {
      ws = this.factory(this.url);
    } catch (error) {
      this.failConnect(new TransportError('CONNECT_FAILED', `cannot open WebSocket: ${(error as Error).message}`));
      this.scheduleReconnect();
      return;
    }
    this.socket = ws;
    ws.onopen = () => {
      if (this.socket !== ws) return;
      try {
        ws.send(encodeSubscribeFrame());
      } catch (error) {
        this.failConnect(new TransportError('CONNECT_FAILED', `cannot subscribe: ${(error as Error).message}`));
        try {
          ws.close();
        } catch {
          /* ignore */
        }
      }
    };
    ws.onmessage = (event) => {
      if (this.socket !== ws) return;
      this.handleMessage(typeof event.data === 'string' ? event.data : String(event.data));
    };
    ws.onerror = () => {
      if (this.socket !== ws) return;
      // Browsers do not expose the error; onclose follows. Keep the previous
      // announcement minimal and let onclose handle state/retry.
    };
    ws.onclose = () => {
      if (this.socket !== ws) return;
      this.socket = null;
      this.handleClose();
    };
  }

  private startHeartbeat(): void {
    if (this.heartbeatTimer) return;
    const beat = () => {
      if (this.currentStatus !== 'online' || !this.socket) return;
      try {
        this.socket.send(encodeHeartbeatFrame());
      } catch {
        /* the socket's own close/error handler will transition state */
      }
    };
    beat();
    this.heartbeatTimer = setInterval(beat, 1000);
  }

  private stopHeartbeat(): void {
    if (this.heartbeatTimer) {
      clearInterval(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
  }

  private handleClose(): void {
    const wasOnline = this.currentStatus === 'online';
    this.stopHeartbeat();
    this.rejectPending('CONNECTION_LOST', 'WebSocket connection closed');
    if (this.manualClose) {
      this.setStatus('disconnected');
      return;
    }
    this.setStatus('offline');
    if (wasOnline) this.everConnected = true;
    this.scheduleReconnect();
  }

  private scheduleReconnect(): void {
    if (this.manualClose || !this.autoReconnect) return;
    if (this.reconnectTimer) return;
    const delay = Math.min(this.reconnectMaxMs, this.reconnectBaseMs * 2 ** Math.min(this.reconnectAttempt, 5));
    this.reconnectAttempt++;
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      if (this.manualClose) return;
      this.openSocket();
    }, delay);
  }

  private failConnect(error: TransportError): void {
    const waiters = this.welcomeWaiters;
    this.welcomeWaiters = [];
    for (const waiter of waiters) waiter.reject(error);
  }

  private handleMessage(raw: string): void {
    let frame;
    try {
      frame = decodeServerFrame(raw);
    } catch (error) {
      this.emitError({ code: 'BAD_FRAME', message: (error as Error).message });
      return;
    }
    if (frame.type === 'error') {
      const error = frame.error ?? { code: 'INTERNAL', message: 'unknown server error' };
      if (frame.rid && this.pending.has(frame.rid)) {
        const pending = this.pending.get(frame.rid)!;
        this.pending.delete(frame.rid);
        clearTimeout(pending.timer);
        pending.reject(new TransportError(error.code, error.message));
      } else {
        this.emit('error', error);
      }
      return;
    }
    if (frame.rid) {
      const pending = this.pending.get(frame.rid);
      if (pending) {
        this.pending.delete(frame.rid);
        clearTimeout(pending.timer);
        const expected = RESPONSE_FOR[pending.type];
        if (expected && expected !== frame.type) {
          pending.reject(
            new TransportError('BAD_RESPONSE', `expected '${expected}' but server replied '${frame.type}'`),
          );
        } else {
          pending.resolve(frame.payload);
        }
      }
    }
    this.dispatch(frame.type, frame.payload, frame.rid);
  }

  private dispatch(type: string, payload: Record<string, unknown>, rid: string | null): void {
    switch (type) {
      case 'welcome': {
        const welcome = payload as TransportEvents['welcome'];
        this.lastWelcome = welcome;
        this.everConnected = true;
        this.reconnectAttempt = 0;
        this.setStatus('online');
        // Keep the robot's pick-pose web link alive while we are connected.
        this.startHeartbeat();
        // Don't emit welcome twice for a request reply: the request resolver
        // gets it too, but UI listeners may want the snapshot either way.
        this.emit('welcome', welcome);
        this.notifyWelcome(welcome);
        break;
      }
      case 'program.started':
      case 'program.stopped':
      case 'program.state':
        this.emit('programState', payload);
        break;
      case 'telemetry':
      case 'program.telemetry':
        this.emit('telemetry', payload as TransportEvents['telemetry']);
        break;
      case 'params.state':
        this.emit('paramsState', payload as TransportEvents['paramsState']);
        break;
      case 'pick.state':
        this.emit('pickState', (payload.pose ?? null) as TransportEvents['pickState']);
        this.emit('pickMeta', {
          valid: Boolean(payload.valid),
          confirmed: Boolean(payload.confirmed),
          active: Boolean(payload.active),
          link: Boolean(payload.link),
        });
        break;
      case 'pick.ack':
        // Heartbeat acknowledgement; no pending request is associated.
        break;
      case 'registry':
      case 'program.list':
      case 'program.loaded':
      case 'program.saved':
      case 'program.deleted':
      case 'program.java':
      case 'pick.recorded':
        // Replies are consumed by the awaiting request (dispatch runs after
        // resolving), so nothing else to do here.
        break;
      default:
        break;
    }
    // `rid` is intentionally unused beyond correlation; broadcasts have null.
    void rid;
  }

  private notifyWelcome(welcome: TransportEvents['welcome']): void {
    const waiters = this.welcomeWaiters;
    this.welcomeWaiters = [];
    for (const waiter of waiters) waiter.resolve(welcome);
  }

  private emitError(error: JsonErrorPayload): void {
    this.emit('error', error);
  }

  request<T = Record<string, unknown>>(
    type: string,
    payload: Record<string, unknown> = {},
    timeoutMs?: number,
  ): Promise<T> {
    if (this.currentStatus !== 'online' || !this.socket) {
      return Promise.reject(new TransportError('OFFLINE', 'offline: robot connection is not ready'));
    }
    const rid = `r${++this.ridCounter}-${Date.now().toString(36)}`;
    const frame = encodeRequestFrame(type, payload, rid);
    return new Promise<T>((resolve, reject) => {
      const timer = setTimeout(() => {
        if (!this.pending.has(rid)) return;
        this.pending.delete(rid);
        reject(new TransportError('TIMEOUT', `request '${type}' timed out after ${timeoutMs ?? this.requestTimeoutMs}ms`));
      }, timeoutMs ?? this.requestTimeoutMs);
      this.pending.set(rid, {
        type,
        resolve: (value) => resolve(value as T),
        reject,
        timer,
      });
      try {
        this.socket!.send(frame);
      } catch (error) {
        this.pending.delete(rid);
        clearTimeout(timer);
        reject(new TransportError('SEND_FAILED', `cannot send '${type}': ${(error as Error).message}`));
      }
    });
  }

  private rejectPending(code: string, message: string): void {
    const entries = [...this.pending.entries()];
    this.pending.clear();
    for (const [, pending] of entries) {
      clearTimeout(pending.timer);
      pending.reject(new TransportError(code, message));
    }
    this.failConnect(new TransportError(code, message));
  }

  disconnect(): void {
    this.manualClose = true;
    this.stopHeartbeat();
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    this.rejectPending('DISCONNECTED', 'disconnected by user');
    const ws = this.socket;
    this.socket = null;
    if (ws) {
      try {
        ws.close();
      } catch {
        /* ignore */
      }
    }
    this.setStatus('disconnected');
    this.lastWelcome = null;
  }

  dispose(): void {
    this.disconnect();
    this.listeners.clear();
  }

  /** Exposed for tests / debugging. */
  get connectedOnce(): boolean {
    return this.everConnected;
  }
}
