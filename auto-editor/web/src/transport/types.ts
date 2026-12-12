/**
 * WS 协议消息类型 —— CONTRACT §3 的完整 discriminated union。
 *
 * 线上格式：消息体为 JSON 字符串，放在 `FtcWebSocketMessage` 的 payload 里
 * （SDK 自动 Base64，两端不用管）。每条消息都有 `type`；请求可带 `rid`，
 * 响应原样回带。
 */

import type { AutoProgram } from '../model/ir';
import type { PoseValue, Registry } from '../model/spec';

// ============================================================ 公共

/** 所有消息都带 `type`；请求可带 `rid` */
export interface MessageBase {
  type: string;
  rid?: string;
}

// ============================================================ C → R（CONTRACT §3.1）

/** 握手 */
export interface HelloMsg extends MessageBase {
  type: 'hello';
}

/** 取 ActionSpec 注册表 */
export interface RegistryGetMsg extends MessageBase {
  type: 'registry.get';
}

/** 列出已保存程序名 */
export interface ProgramListMsg extends MessageBase {
  type: 'program.list';
}

/** 读程序 */
export interface ProgramLoadMsg extends MessageBase {
  type: 'program.load';
  name: string;
}

/** 写程序 + sync() */
export interface ProgramSaveMsg extends MessageBase {
  type: 'program.save';
  name: string;
  program: AutoProgram;
}

/** 删 */
export interface ProgramDeleteMsg extends MessageBase {
  type: 'program.delete';
  name: string;
}

/** 返回生成的 Java 源码字符串 */
export interface ProgramExportJavaMsg extends MessageBase {
  type: 'program.exportJava';
  program: AutoProgram;
}

/** 置为主程序（下一局自动 init 生效） */
export interface ProgramRunMsg extends MessageBase {
  type: 'program.run';
  name: string;
}

/**
 * 把已保存的程序设为主程序（`auto_program.json`）。
 *
 * 为什么需要单独一条：`program.save` 写的是 `auto_programs/<name>.json`，
 * 而机器人开机只读主文件 `auto_program.json`。没有这条，「另存为 X」之后
 * 下一局开机加载的还是旧程序 —— 这是联调时最容易踩的坑。
 */
export interface ProgramSetMainMsg extends MessageBase {
  type: 'program.setMain';
  name: string;
}

/** 开始采样 */
export interface CalibStartMsg extends MessageBase {
  type: 'calib.start';
}

/** 停止采样 */
export interface CalibStopMsg extends MessageBase {
  type: 'calib.stop';
}

/** 导出 poses 数组 */
export interface CalibExportMsg extends MessageBase {
  type: 'calib.export';
  name: string;
}

/** 仅 demo 服务用：跳到指定时刻 */
export interface SimTickMsg extends MessageBase {
  type: 'sim.tick';
  ms: number;
}

/** 全部 C → R 消息 */
export type ClientMessage =
  | HelloMsg
  | RegistryGetMsg
  | ProgramListMsg
  | ProgramLoadMsg
  | ProgramSaveMsg
  | ProgramDeleteMsg
  | ProgramExportJavaMsg
  | ProgramRunMsg
  | ProgramSetMainMsg
  | CalibStartMsg
  | CalibStopMsg
  | CalibExportMsg
  | SimTickMsg;

export type ClientMessageType = ClientMessage['type'];

// ============================================================ R → C（CONTRACT §3.2）

/** 握手回应 */
export interface WelcomeMsg extends MessageBase {
  type: 'welcome';
  robot: string;
  version: string;
  proto: 1;
  hasProgram: boolean;
}

/** ActionSpec JSON（§2） */
export interface RegistryMsg extends MessageBase {
  type: 'registry';
  /** 部分服务端会直接平铺 registry 字段；这里统一收在 registry 里，另留 index signature 容错 */
  registry: Registry;
}

export interface ProgramListResultMsg extends MessageBase {
  type: 'program.list';
  names: string[];
}

export interface ProgramLoadedMsg extends MessageBase {
  type: 'program.loaded';
  name: string;
  program: AutoProgram;
}

export interface ProgramSavedMsg extends MessageBase {
  type: 'program.saved';
  name: string;
  ok: true;
}

export interface ProgramJavaMsg extends MessageBase {
  type: 'program.java';
  source: string;
}

export interface ErrorMsg extends MessageBase {
  type: 'error';
  rid?: string;
  message: string;
}

/** trace 回放数据（CONTRACT §3.2 / §4.3：拖动时间轴 = 回放已录制 trace） */
export interface TraceDataMsg extends MessageBase {
  type: 'trace.data';
  /** 程序内容指纹，用于确认 trace 与当前程序匹配 */
  programHash: string;
  samples: TraceSample[];
}

/** 一个 trace 采样点 */
export interface TraceSample {
  ms: number;
  x: number;
  y: number;
  heading: number;
  nodeId?: string;
}

/** 标定状态 */
export interface CalibStatusMsg extends MessageBase {
  type: 'calib.status';
  recording: boolean;
  samples: number;
  elapsedMs: number;
}

/** 标定结果 */
export interface CalibResultMsg extends MessageBase {
  type: 'calib.result';
  poses: PoseValue[];
}

/**
 * 遥测帧（CONTRACT §4.2，20Hz）
 */
export interface TelemetryMsg extends MessageBase {
  type: 'telemetry';
  ms: number;
  x: number;
  y: number;
  heading: number;
  state: string;
  nodeId: string;
  /** `fired/target` */
  shots: string;
  cycles: number;
  inForbidden: boolean;
  zones: string;
  queue: string;
  remainingMs: number;
  /** 近 3s 抽稀轨迹（可选，用于前端即时画） */
  trail?: [number, number][];
}

/** 全部 R → C 消息 */
export type ServerMessage =
  | WelcomeMsg
  | RegistryMsg
  | ProgramListResultMsg
  | ProgramLoadedMsg
  | ProgramSavedMsg
  | ProgramJavaMsg
  | ErrorMsg
  | TraceDataMsg
  | CalibStatusMsg
  | CalibResultMsg
  | TelemetryMsg;

export type ServerMessageType = ServerMessage['type'];

/** 任意一条线上消息 */
export type AnyMessage = ClientMessage | ServerMessage;

// ============================================================ 收窄工具

/** `type` → 消息体 的映射（写 handler 时用 `ServerMessageOf<'telemetry'>`） */
export interface ServerMessageMap {
  welcome: WelcomeMsg;
  registry: RegistryMsg;
  'program.list': ProgramListResultMsg;
  'program.loaded': ProgramLoadedMsg;
  'program.saved': ProgramSavedMsg;
  'program.java': ProgramJavaMsg;
  error: ErrorMsg;
  'trace.data': TraceDataMsg;
  'calib.status': CalibStatusMsg;
  'calib.result': CalibResultMsg;
  telemetry: TelemetryMsg;
}

/** 取某 `type` 的 R→C 消息类型 */
export type ServerMessageOf<T extends ServerMessageType> = ServerMessageMap[T];

/**
 * 把不可信的 JSON（`unknown`）收窄为 `ServerMessage`。
 * 只做最小必要校验（必须有 string 类型的 `type`），字段级校验交给各 handler。
 */
export function asServerMessage(raw: unknown): ServerMessage | null {
  if (typeof raw !== 'object' || raw === null) return null;
  const rec = raw as Record<string, unknown>;
  if (typeof rec.type !== 'string') return null;
  return raw as ServerMessage;
}

/** 把不可信的 JSON 收窄为 C→R 消息（mock / 测试用） */
export function asClientMessage(raw: unknown): ClientMessage | null {
  if (typeof raw !== 'object' || raw === null) return null;
  const rec = raw as Record<string, unknown>;
  if (typeof rec.type !== 'string') return null;
  return raw as ClientMessage;
}

/** 从一条 R→C 消息里安全取出 `rid` */
export function ridOf(msg: { rid?: string }): string | undefined {
  return msg.rid;
}
