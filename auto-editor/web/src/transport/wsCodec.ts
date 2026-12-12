/**
 * 线上帧编解码 —— 对齐 FTC SDK 的 `FtcWebSocketMessage`。
 *
 * 机器人端（`AutoEditorNamespaceHandler`）收发的都是 SDK 的
 * `org.firstinspires.ftc.robotcore.internal.webserver.websockets.FtcWebSocketMessage`，
 * 它只有 `namespace` / `type` / `payload` 三个 **String** 字段，且用**裸 Gson**
 * （`SimpleGson.getInstance()` = `new Gson()`，无自定义 adapter）序列化。
 *
 * 所以线上帧长这样（注意 payload 是**字符串**，不是对象）：
 * ```json
 * {"namespace":"auto-editor","type":"telemetry","payload":"{\"x\":1}"}
 * ```
 *
 * 官方 javadoc 声称 payload 会「transparently converted to and from Base64」，
 * 但 11.0.0 的字节码里并没有 Base64 调用，所以两种形态都可能出现 —— 解码时都要兼容。
 *
 * 另外服务端出站 `sendTo` 在带 rid 时会把业务体再包一层
 * `{"rid":"..","payload":{...业务 JSON...}}`（`wrapPayload`），解码要往里再解一层。
 */

import type { ClientMessage, ServerMessage } from './types';

/** CONTRACT §3.1 的 namespace，与 Java 侧 `AutoEditorNamespaceHandler.NAMESPACE` 一致 */
export const WS_NAMESPACE = 'auto-editor';

/** 解码失败的哨兵（区分「解出来就是 null」和「解不出来」） */
const FAILED = Symbol('wsCodec.failed');

/** 是否是普通对象（排除 null / 数组） */
function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/**
 * 把 Base64 文本解回字符串。
 * `atob()` 只给 latin1 字节串，中文 payload 需要按 UTF-8 再解一次。
 * 任何一步失败都返回 `null`（绝不抛）。
 */
function decodeBase64Text(text: string): string | null {
  if (typeof atob !== 'function') return null;
  let binary: string;
  try {
    binary = atob(text);
  } catch {
    return null;
  }
  try {
    const bytes = new Uint8Array(binary.length);
    for (let i = 0; i < binary.length; i += 1) {
      bytes[i] = binary.charCodeAt(i) & 0xff;
    }
    if (typeof TextDecoder === 'function') {
      return new TextDecoder('utf-8').decode(bytes);
    }
    return binary;
  } catch {
    return binary;
  }
}

/**
 * 解一层「可能是字符串」的值：
 * - 字符串 → 先当 JSON 解析；失败再当 Base64 解出文本后解析；
 * - 其它值原样返回（对象直接用）。
 *
 * 解不出来返回 {@link FAILED}，不抛异常。
 */
function decodeLooseValue(value: unknown): unknown | typeof FAILED {
  if (typeof value !== 'string') return value;

  const text = value.trim();
  if (text === '') return FAILED;

  try {
    return JSON.parse(text);
  } catch {
    /* 不是明文 JSON，试 Base64 */
  }

  const decoded = decodeBase64Text(text);
  if (decoded === null) return FAILED;
  try {
    return JSON.parse(decoded);
  } catch {
    return FAILED;
  }
}

/**
 * 把一条 C→R 消息编码成 SDK 线上帧。
 *
 * 产出 `{"namespace":"auto-editor","type":"<msg.type>","payload":"<业务 JSON 字符串>"}`；
 * 业务 JSON 保留 `rid` 等字段，但**去掉 `type`**（它在信封上）。
 *
 * 注意：不包 `{"rid","payload"}` 信封 —— 服务端 `onMessage` 两种写法都收。
 */
export function encodeClientFrame(msg: ClientMessage): string {
  const body: Record<string, unknown> = {};
  for (const key of Object.keys(msg)) {
    if (key === 'type') continue;
    const value = (msg as unknown as Record<string, unknown>)[key];
    if (value === undefined) continue;
    body[key] = value;
  }
  return JSON.stringify({
    namespace: WS_NAMESPACE,
    type: msg.type,
    payload: JSON.stringify(body),
  });
}

/**
 * 把一帧线上数据解成 `ServerMessage`；解不出来返回 `null`（**绝不抛**）。
 *
 * 依次尝试：
 * 1. `JSON.parse(raw)`；
 * 2. 若顶层是 `{namespace?, type, payload}` 信封 → 取 `payload`，
 *    字符串则再 `JSON.parse`（失败则先 `atob()` 再 parse，兼容 Base64），对象则直接用；
 * 3. 若业务体是服务端的 rid 信封 `{rid, payload}` → 再往里解一层，
 *    `rid` 提到顶层，业务字段从内层 `payload` 展开；
 * 4. 若本来就是扁平 `{type:"welcome", robot:...}` → 原样返回（兼容 mock / 未来改协议）；
 * 5. 最终对象没有 string 类型的 `type` → `null`。
 */
export function decodeServerFrame(raw: string): ServerMessage | null {
  let root: unknown;
  try {
    root = JSON.parse(raw);
  } catch {
    return null;
  }
  if (!isRecord(root)) return null;

  /** 信封上的 type（权威：SDK 按它路由） */
  let type: string | null = typeof root.type === 'string' ? root.type : null;
  /** 顶层或 rid 信封里的 rid */
  let rid: string | null = typeof root.rid === 'string' ? root.rid : null;
  /** 解出来的业务体；`null` 表示「这条不是信封，用 root 本身」 */
  let body: Record<string, unknown> | null = null;

  // 2. 信封：有 payload 字段且 type 是 string
  if (type !== null && 'payload' in root) {
    const payload = decodeLooseValue(root.payload);
    if (payload === FAILED) return null;
    body = isRecord(payload) ? payload : {};
  }

  // 3. 服务端带 rid 的信封：{"rid":"..","payload":{...}} 再解一层
  if (body !== null && 'payload' in body && 'rid' in body) {
    if (rid === null && typeof body.rid === 'string') rid = body.rid;
    const inner = decodeLooseValue(body.payload);
    if (inner === FAILED) return null;
    body = isRecord(inner) ? inner : {};
  }

  const merged: Record<string, unknown> = body !== null ? { ...body } : { ...root };
  if (type !== null) merged.type = type;
  if (rid !== null && merged.rid === undefined) merged.rid = rid;

  // 5. 必须有 string 类型的 type
  if (typeof merged.type !== 'string') return null;

  return merged as unknown as ServerMessage;
}
