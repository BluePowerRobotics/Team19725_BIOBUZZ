/**
 * 真 WebSocket 传输 —— 连 FTC Driver Station 的机器人端（端口 8081）。
 *
 * URL 规则（CONTRACT §3）：
 * 1. `?ws=ws://10.1.2.3:8081` → 原样使用
 * 2. `?ws=10.1.2.3:8081`        → 补 `ws://` 前缀
 * 3. 无 `?ws=`                  → `ws://<location.hostname>:8081`
 *
 * 机器人不会主动重连，所以断线后按指数退避自动重试（上限 5s），
 * `close()` 会停掉重试。
 */

import { Emitter, type MessageHandler, type StatusHandler, type Transport, type TransportStatus } from './Transport';
import { asServerMessage, type ClientMessage, type ServerMessage } from './types';

/** 机器人端默认端口（CONTRACT §3） */
export const DEFAULT_WS_PORT = 8081;

/** 重试退避上限 */
const MAX_RETRY_DELAY_MS = 5000;

/** 把 `?ws=` 的值规整成合法 ws URL */
export function normalizeWsUrl(raw: string): string {
  const text = raw.trim();
  if (text === '') return defaultWsUrl();
  if (/^wss?:\/\//i.test(text)) return text;
  if (/^https?:\/\//i.test(text)) return text.replace(/^http/i, 'ws');
  return `ws://${text}`;
}

/** 默认 URL：`ws://<location.hostname>:8081` */
export function defaultWsUrl(): string {
  if (typeof location === 'undefined') return `ws://localhost:${DEFAULT_WS_PORT}`;
  return `ws://${location.hostname}:${DEFAULT_WS_PORT}`;
}

/**
 * 从当前 URL 的 `?ws=` 取覆盖值。
 * 无 DOM 环境（SSR / 测试）返回 `null`。
 */
export function wsUrlFromQuery(search?: string): string | null {
  if (typeof location === 'undefined' && search === undefined) return null;
  const qs = search ?? (typeof location === 'undefined' ? '' : location.search);
  const params = new URLSearchParams(qs);
  const v = params.get('ws');
  return v === null ? null : normalizeWsUrl(v);
}

/** 解析最终使用的 URL */
export function resolveWsUrl(override?: string | null): string {
  if (override !== undefined && override !== null && override.trim() !== '') {
    return normalizeWsUrl(override);
  }
  return wsUrlFromQuery() ?? defaultWsUrl();
}

export interface WsTransportOptions {
  /** 显式 URL；缺省走 `?ws=` → `location.hostname:8081` */
  url?: string;
  /** 是否自动重连，默认 true */
  autoReconnect?: boolean;
  /** WebSocket 构造器注入（测试用） */
  socketFactory?: (url: string) => WebSocket;
}

/** 真 WebSocket 实现 */
export class WsTransport implements Transport {
  readonly url: string;

  private readonly autoReconnect: boolean;
  private readonly socketFactory: (url: string) => WebSocket;
  private readonly messages = new Emitter<ServerMessage>();
  private readonly statuses = new Emitter<TransportStatus>();

  private socket: WebSocket | null = null;
  private retryTimer: ReturnType<typeof setTimeout> | null = null;
  private retryDelay = 500;
  private manualClose = false;
  /** 待发队列：连接建立前的消息先存着 */
  private pending: ClientMessage[] = [];

  status: TransportStatus = 'closed';

  constructor(options: WsTransportOptions = {}) {
    this.url = resolveWsUrl(options.url);
    this.autoReconnect = options.autoReconnect ?? true;
    this.socketFactory =
      options.socketFactory ??
      ((url: string): WebSocket => {
        if (typeof WebSocket === 'undefined') {
          throw new Error('当前环境没有 WebSocket');
        }
        return new WebSocket(url);
      });
  }

  connect(): void {
    if (this.socket !== null || this.status === 'connecting') return;
    this.manualClose = false;
    this.clearRetry();
    this.setStatus('connecting');

    let socket: WebSocket;
    try {
      socket = this.socketFactory(this.url);
    } catch (err) {
      console.warn('[ws] 建立连接失败', err);
      this.setStatus('closed');
      this.scheduleRetry();
      return;
    }
    this.socket = socket;

    socket.onopen = (): void => {
      this.retryDelay = 500;
      this.setStatus('open');
      // 冲掉积压
      const queued = this.pending;
      this.pending = [];
      for (const msg of queued) this.rawSend(msg);
      // CONTRACT §3：连上先握手
      this.rawSend({ type: 'hello' });
      this.rawSend({ type: 'registry.get' });
    };

    socket.onmessage = (ev: MessageEvent): void => {
      this.handleRaw(ev.data);
    };

    socket.onerror = (): void => {
      // onerror 后一定会跟 onclose，这里不重复处理
    };

    socket.onclose = (): void => {
      this.socket = null;
      this.setStatus('closed');
      if (!this.manualClose) this.scheduleRetry();
    };
  }

  close(): void {
    this.manualClose = true;
    this.clearRetry();
    this.pending = [];
    const socket = this.socket;
    this.socket = null;
    if (socket !== null) {
      socket.onopen = null;
      socket.onmessage = null;
      socket.onerror = null;
      socket.onclose = null;
      try {
        socket.close();
      } catch {
        /* 忽略 */
      }
    }
    this.setStatus('closed');
  }

  send(msg: ClientMessage): void {
    if (this.socket !== null && this.socket.readyState === 1 /* OPEN */) {
      this.rawSend(msg);
      return;
    }
    if (this.pending.length >= 64) this.pending.shift();
    this.pending.push(msg);
    if (this.status !== 'connecting') console.warn('[ws] 未连接，消息入队', msg.type);
  }

  onMessage(cb: MessageHandler): () => void {
    return this.messages.on(cb);
  }

  onStatus(cb: StatusHandler): () => void {
    // 订阅时立即回放一次当前状态，省得组件错过
    cb(this.status);
    return this.statuses.on(cb);
  }

  // ---------------------------------------------------------- 内部

  private rawSend(msg: ClientMessage): void {
    const socket = this.socket;
    if (socket === null) return;
    try {
      socket.send(JSON.stringify(msg));
    } catch (err) {
      console.warn('[ws] 发送失败', msg.type, err);
    }
  }

  private handleRaw(data: unknown): void {
    if (typeof data !== 'string') {
      console.warn('[ws] 收到非文本帧，已忽略');
      return;
    }
    let parsed: unknown;
    try {
      parsed = JSON.parse(data);
    } catch {
      console.warn('[ws] 收到非 JSON 文本，已忽略');
      return;
    }
    const msg = asServerMessage(parsed);
    if (msg === null) {
      console.warn('[ws] 消息缺少 type，已忽略');
      return;
    }
    this.messages.emit(msg);
  }

  private setStatus(next: TransportStatus): void {
    if (this.status === next) return;
    this.status = next;
    this.statuses.emit(next);
  }

  private scheduleRetry(): void {
    if (!this.autoReconnect || this.retryTimer !== null) return;
    const delay = this.retryDelay;
    this.retryDelay = Math.min(MAX_RETRY_DELAY_MS, this.retryDelay * 2);
    this.retryTimer = setTimeout(() => {
      this.retryTimer = null;
      if (!this.manualClose) this.connect();
    }, delay);
  }

  private clearRetry(): void {
    if (this.retryTimer !== null) {
      clearTimeout(this.retryTimer);
      this.retryTimer = null;
    }
  }
}

/** 工厂：按 `?ws=` / 默认规则建一个 WS 传输 */
export function createWsTransport(options: WsTransportOptions = {}): WsTransport {
  return new WsTransport(options);
}
