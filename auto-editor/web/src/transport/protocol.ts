/**
 * Wire codec for the Auto Studio Windows/Android WebSocket bridge.
 *
 * The robot uses FtcWebSocketMessage envelopes. The outer `payload` is always
 * a JSON *string*; business requests additionally put `{rid, payload}` inside
 * that string. Subscribing is mandatory before any other frame is accepted.
 */
import { API_VERSION, NAMESPACE } from '../ir/constants';
import type { JsonErrorPayload } from '../ir/types';

export interface DecodedServerFrame {
  /** Outer message type (welcome, program.state, error, ...). */
  type: string;
  /** Correlation id from the reply envelope, or null for broadcasts. */
  rid: string | null;
  /** Business payload with apiVersion added by the server. */
  payload: Record<string, unknown>;
  error?: JsonErrorPayload;
}

export interface ServerEnvelope {
  rid?: string | null;
  type?: string;
  payload?: unknown;
  apiVersion?: number;
  code?: string;
  message?: string;
}

function isObject(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/** Frame sent immediately after the socket opens. */
export function encodeSubscribeFrame(namespace = NAMESPACE): string {
  return JSON.stringify({
    namespace: 'system',
    type: 'subscribeToNamespace',
    payload: namespace,
  });
}

/** Business request frame: outer type is the request type, inner payload carries the rid. */
export function encodeRequestFrame(type: string, payload: Record<string, unknown>, rid: string): string {
  return JSON.stringify({
    namespace: NAMESPACE,
    type,
    payload: JSON.stringify({
      rid,
      payload: { apiVersion: API_VERSION, ...payload },
    }),
  });
}

/**
 * Frame without a correlation id, used by periodic heartbeats. The server
 * accepts requests whose rid is absent (null) and answers with rid null.
 */
export function encodeUncorrelatedFrame(type: string, payload: Record<string, unknown> = {}): string {
  return JSON.stringify({
    namespace: NAMESPACE,
    type,
    payload: JSON.stringify({ payload: { apiVersion: API_VERSION, ...payload } }),
  });
}

/** `pick.heartbeat` sent every second while the robot socket is connected. */
export function encodeHeartbeatFrame(): string {
  return encodeUncorrelatedFrame('pick.heartbeat');
}

/** Parse a raw server frame into its envelope, payload object and error fields. */
export function decodeServerFrame(raw: string): DecodedServerFrame {
  let outer: unknown;
  try {
    outer = JSON.parse(raw);
  } catch (e) {
    throw new Error(`invalid server frame JSON: ${(e as Error).message}`);
  }
  if (!isObject(outer)) throw new Error('server frame must be a JSON object');
  const type = typeof outer.type === 'string' ? outer.type : '';
  let body: Record<string, unknown> = {};
  if (typeof outer.payload === 'string') {
    try {
      const parsed = JSON.parse(outer.payload);
      if (isObject(parsed)) body = parsed;
    } catch {
      body = {};
    }
  } else if (isObject(outer.payload)) {
    body = outer.payload;
  } else if (isObject(outer)) {
    body = outer;
  }
  const rid = typeof body.rid === 'string' ? body.rid : null;
  const inner = isObject(body.payload) ? body.payload : isObject(outer.payload) ? (outer.payload as Record<string, unknown>) : {};
  const payload = { apiVersion: API_VERSION, ...inner };
  if (type === 'error') {
    const code = typeof inner.code === 'string' ? inner.code : 'INTERNAL';
    const message = typeof inner.message === 'string' ? inner.message : 'unknown server error';
    return { type, rid, payload, error: { code, message } };
  }
  return { type, rid, payload };
}

/** Extract a `?ws=host:port` style address. Returns null when absent. */
export function parseWsParam(search: string): string | null {
  const params = new URLSearchParams(search);
  const ws = params.get('ws');
  if (!ws || ws.trim() === '') return null;
  return ws.trim();
}

/** Normalize `host` / `host:port` / `ws://host:port` to a ws:// URL. */
export function normalizeWsUrl(value: string): string {
  const trimmed = value.trim();
  if (/^wss?:\/\//i.test(trimmed)) return trimmed.replace(/\/+$/, '');
  if (/^https?:\/\//i.test(trimmed)) return trimmed.replace(/^http/i, 'ws').replace(/\/+$/, '');
  const hasPort = /:\d+$/.test(trimmed);
  return `ws://${trimmed}${hasPort ? '' : ':8081'}`;
}
