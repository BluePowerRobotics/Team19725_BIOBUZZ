/**
 * 传输层统一入口。
 *
 * ```ts
 * import { createTransport } from './transport';
 * const t = createTransport('mock');   // 没有机器人 → mock
 * const t2 = createTransport('ws');    // 真机
 * ```
 *
 * 默认策略（`createTransport()` 无参）：有 `?mock=1` 或 `?ws=` 缺省时用 mock，
 * 详见 `defaultTransportKind()`。
 */

import { MockTransport } from './mockTransport';
import type { Transport, TransportKind } from './Transport';
import { WsTransport } from './wsTransport';

export type {
  Transport,
  TransportKind,
  TransportStatus,
  MessageHandler,
  StatusHandler,
} from './Transport';
export { Emitter } from './Transport';

export * from './types';

export { MOCK_REGISTRY, MOCK_PROGRAM, MOCK_TRACE, MOCK_ALLY_ZONES, buildMockTrace, pointInPoly, sampleTrace } from './mockData';
export { MockTransport, TELEMETRY_HZ } from './mockTransport';
export type { MockTransportOptions } from './mockTransport';
export {
  WsTransport,
  createWsTransport,
  defaultWsUrl,
  normalizeWsUrl,
  resolveWsUrl,
  wsUrlFromQuery,
  DEFAULT_WS_PORT,
} from './wsTransport';
export type { WsTransportOptions } from './wsTransport';
export { WS_NAMESPACE, decodeServerFrame, encodeClientFrame } from './wsCodec';

/**
 * 默认该用哪种传输。
 *
 * 规则：
 * - `?mock=1` → `'mock'`（强制离线演示）
 * - `?ws=...` → `'ws'`（指定了真机地址就用 ws）
 * - 否则 → `'mock'`（**默认离线**，保证没有机器人时 UI 一定跑得起来）
 */
export function defaultTransportKind(): TransportKind {
  if (typeof location === 'undefined') return 'mock';
  const params = new URLSearchParams(location.search);
  if (params.get('mock') === '1') return 'mock';
  if (params.get('ws') !== null && params.get('ws') !== '') return 'ws';
  return 'mock';
}

/** 建一个传输实例 */
export function createTransport(kind: TransportKind = defaultTransportKind()): Transport {
  return kind === 'ws' ? new WsTransport() : new MockTransport();
}
