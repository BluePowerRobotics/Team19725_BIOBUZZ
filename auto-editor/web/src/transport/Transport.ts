/**
 * Transport 抽象 —— 上层（store / 组件）只认这个接口。
 *
 * 两个实现：
 * - `wsTransport`   真 WebSocket，连机器人 8081（或 `?ws=` 覆盖）
 * - `mockTransport` 完全离线的演示替身（内置 registry / 程序 / trace / 遥测）
 *
 * 用法：
 * ```ts
 * const t = createTransport('mock');
 * const off = t.onMessage((m) => { ... });
 * t.connect();
 * t.send({ type: 'registry.get' });
 * ```
 */

import type { ClientMessage, ServerMessage } from './types';

/** 连接状态 */
export type TransportStatus = 'connecting' | 'open' | 'closed';

/** 消息处理回调；不做异常隔离——回调抛出会中断本次分发 */
export type MessageHandler = (msg: ServerMessage) => void;

/** 状态变化回调 */
export type StatusHandler = (status: TransportStatus) => void;

/** 传输层接口 */
export interface Transport {
  /** 发一条 C→R 消息；未连接时安全丢弃（并 console.warn） */
  send(msg: ClientMessage): void;
  /** 订阅 R→C 消息；返回取消订阅函数 */
  onMessage(cb: MessageHandler): () => void;
  /** 订阅状态变化；返回取消订阅函数 */
  onStatus(cb: StatusHandler): () => void;
  /** 建立连接（幂等） */
  connect(): void;
  /** 关闭连接（幂等）；关闭后可再次 `connect()` */
  close(): void;
  /** 当前状态（快照；变化请用 `onStatus`） */
  status: TransportStatus;
}

/** 传输种类 */
export type TransportKind = 'ws' | 'mock';

/** 一堆订阅者的通用分发器（两个实现共用） */
export class Emitter<T> {
  private readonly handlers = new Set<(v: T) => void>();

  /** 订阅；返回退订函数 */
  on(cb: (v: T) => void): () => void {
    this.handlers.add(cb);
    return () => {
      this.handlers.delete(cb);
    };
  }

  /** 广播（对快照迭代，允许回调内退订） */
  emit(v: T): void {
    for (const cb of [...this.handlers]) {
      cb(v);
    }
  }

  /** 当前订阅数（泄漏排查用） */
  get size(): number {
    return this.handlers.size;
  }

  clear(): void {
    this.handlers.clear();
  }
}
