/**
 * Mock 传输 —— **没有机器人时的完整替身**（CONTRACT §6 硬要求）。
 *
 * 行为：
 * - `connect()` 后 200ms 回 `welcome`（模拟握手延迟），随即推 `registry` 与内置程序
 * - 发 `program.load` 回 `program.loaded`
 * - 发 `program.save` 回 `program.saved`（存进内存 Map）
 * - 发 `trace.data` 请求 → 回内置 MOCK_TRACE（用 `programHash` 标识）
 * - 20Hz `setInterval` 推 `telemetry`，位置来自 MOCK_TRACE 的插值 —— 所以遥测天然「平滑」
 * - 发 `sim.tick` 可跳到指定时刻（拖动时间轴回放用）
 *
 * 全部离线，`close()` 就停。
 */

import { AUTONOMOUS_DURATION_MS, type AutoProgram } from '../model/ir';
import { Emitter, type MessageHandler, type StatusHandler, type Transport, type TransportStatus } from './Transport';
import { MOCK_REGISTRY, MOCK_PROGRAM, pointInPoly, sampleTrace, MOCK_TRACE } from './mockData';
import type { ClientMessage, ServerMessage } from './types';

/** 遥测频率 20Hz（CONTRACT §4.2） */
export const TELEMETRY_HZ = 20;

/** 模拟握手延迟 */
const HANDSHAKE_DELAY_MS = 200;

/** 模拟每帧耗时（真实 tick 用 performance.now，但 mock 用固定步长保证可复现） */
const FRAME_MS = 1000 / TELEMETRY_HZ;

/** mock 里 nodeId 的时间轴 → 节点映射（与 MOCK_PROGRAM 一致） */
function nodeAt(ms: number): { nodeId: string; state: string; cycles: number; shots: string } {
  const p = MOCK_PROGRAM.nodes.filter((n) => n.lane === 'robot');
  const hit = p.find((n) => ms >= n.t.start && ms < n.t.start + Math.max(n.t.dur, 1));
  const title = hit?.title ?? 'STOP';
  const shotsFired = Math.min(4, 4 + Math.floor(Math.max(0, ms - 8000) / 4200));
  const cycles = Math.min(2, Math.floor(Math.max(0, ms - 12800) / 9700) + 1);
  return {
    nodeId: hit?.id ?? 'n13',
    state: title,
    cycles: ms < 12800 ? 0 : cycles,
    shots: `${Math.min(shotsFired, 8)}/8`,
  };
}

export interface MockTransportOptions {
  /** 初始程序；缺省用 MOCK_PROGRAM */
  program?: AutoProgram;
  /** 遥测推进速度倍率，1 = 实时 */
  speed?: number;
}

/** 完全离线的传输实现 */
export class MockTransport implements Transport {
  private readonly messages = new Emitter<ServerMessage>();
  private readonly statuses = new Emitter<TransportStatus>();

  private timer: ReturnType<typeof setInterval> | null = null;
  private handshakeTimer: ReturnType<typeof setTimeout> | null = null;
  private clockMs = 0;
  private lastTickWall = 0;
  /** 手动跳转标志：置位后下一帧不推进时间 */
  private holdMs: number | null = null;

  private readonly programs = new Map<string, AutoProgram>([['AutoRed', cloneJson(MOCK_PROGRAM)]]);
  private current = 'AutoRed';
  private calibSamples: { x: number; y: number; heading: number }[] = [];
  private calibStartMs = 0;
  private calibTimer: ReturnType<typeof setInterval> | null = null;
  /** 当前正在处理的请求的 rid（用于「响应原样回带」） */
  private replyRid: string | null = null;

  readonly speed: number;

  status: TransportStatus = 'closed';

  constructor(options: MockTransportOptions = {}) {
    this.speed = options.speed ?? 1;
    if (options.program !== undefined) {
      this.programs.set(options.program.name, cloneJson(options.program));
      this.current = options.program.name;
    }
  }

  // ---------------------------------------------------------- Transport

  connect(): void {
    if (this.status === 'open' || this.status === 'connecting') return;
    this.setStatus('connecting');

    this.handshakeTimer = setTimeout(() => {
      this.handshakeTimer = null;
      if (this.status !== 'connecting') return;
      this.setStatus('open');
      this.emit({
        type: 'welcome',
        robot: 'biobuzz-mock',
        version: '1.0.0-mock',
        proto: 1,
        hasProgram: true,
      });
      this.emit({ type: 'registry', registry: cloneJson(MOCK_REGISTRY) });
      this.emit({
        type: 'program.loaded',
        name: this.current,
        program: cloneJson(this.programs.get(this.current) ?? MOCK_PROGRAM),
      });
      this.emit({ type: 'trace.data', programHash: hashProgram(this.current), samples: MOCK_TRACE });
      this.startTelemetry();
    }, HANDSHAKE_DELAY_MS);
  }

  close(): void {
    if (this.handshakeTimer !== null) {
      clearTimeout(this.handshakeTimer);
      this.handshakeTimer = null;
    }
    this.stopTelemetry();
    this.stopCalibTimer();
    this.setStatus('closed');
  }

  send(msg: ClientMessage): void {
    if (this.status !== 'open') {
      console.warn('[mock] 未连接，消息丢弃', msg.type);
      return;
    }
    // 处理期间，emit 出去的响应自动回带 rid（CONTRACT §3）
    const prevRid = this.replyRid;
    this.replyRid = msg.rid ?? null;
    try {
      this.handle(msg);
    } finally {
      this.replyRid = prevRid;
    }
  }

  private handle(msg: ClientMessage): void {
    switch (msg.type) {
      case 'hello':
        this.emit({
          type: 'welcome',
          robot: 'biobuzz-mock',
          version: '1.0.0-mock',
          proto: 1,
          hasProgram: this.programs.size > 0,
        });
        return;
      case 'registry.get':
        this.emit({ type: 'registry', registry: cloneJson(MOCK_REGISTRY) });
        return;
      case 'program.list':
        this.emit({ type: 'program.list', names: [...this.programs.keys()] });
        return;
      case 'program.load': {
        const found = this.programs.get(msg.name);
        if (found === undefined) {
          this.emit({ type: 'error', rid: msg.rid, message: `找不到程序 "${msg.name}"` });
          return;
        }
        this.current = msg.name;
        this.emit({ type: 'program.loaded', name: msg.name, program: cloneJson(found) });
        this.emit({ type: 'trace.data', programHash: hashProgram(msg.name), samples: MOCK_TRACE });
        return;
      }
      case 'program.save':
        this.programs.set(msg.name, cloneJson(msg.program));
        this.current = msg.name;
        this.emit({ type: 'program.saved', name: msg.name, ok: true });
        return;
      case 'program.delete':
        this.programs.delete(msg.name);
        this.emit({ type: 'program.list', names: [...this.programs.keys()] });
        return;
      case 'program.exportJava':
        this.emit({ type: 'program.java', source: fakeJava(msg.program) });
        return;
      case 'program.run': {
        // 与真机一致：program.run 回的是 program.loaded（热重启）
        const target = this.programs.get(msg.name);
        if (target === undefined) {
          this.emit({ type: 'error', rid: msg.rid, message: `找不到程序 "${msg.name}"` });
          return;
        }
        this.current = msg.name;
        this.emit({ type: 'program.loaded', name: msg.name, program: cloneJson(target) });
        this.emit({ type: 'trace.data', programHash: hashProgram(msg.name), samples: MOCK_TRACE });
        return;
      }
      case 'program.setMain': {
        const target = this.programs.get(msg.name);
        if (target === undefined) {
          this.emit({ type: 'error', rid: msg.rid, message: `找不到程序 "${msg.name}"` });
          return;
        }
        this.emit({ type: 'program.saved', name: msg.name, ok: true });
        return;
      }
      case 'calib.start':
        this.startCalib();
        return;
      case 'calib.stop':
        this.stopCalibTimer();
        this.emit({
          type: 'calib.status',
          recording: false,
          samples: this.calibSamples.length,
          elapsedMs: this.clockMs - this.calibStartMs,
        });
        return;
      case 'calib.export': {
        const poses = this.calibSamples.length > 0 ? this.calibSamples : MOCK_TRACE.map(toPose);
        this.emit({ type: 'calib.result', poses: poses.slice(0, 200) });
        return;
      }
      case 'sim.tick':
        this.holdMs = Math.max(0, Math.min(AUTONOMOUS_DURATION_MS, msg.ms));
        return;
      default:
        return;
    }
  }

  onMessage(cb: MessageHandler): () => void {
    return this.messages.on(cb);
  }

  onStatus(cb: StatusHandler): () => void {
    cb(this.status);
    return this.statuses.on(cb);
  }

  // ---------------------------------------------------------- 内部

  private emit(msg: ServerMessage): void {
    // CONTRACT §3：请求带 `rid` 时，「响应原样回带」。
    // 处理请求期间由 `send()` 置位 `replyRid`，定时器产生的主动帧（telemetry 等）
    // 不在 send() 调用栈里，因此不会被误加 rid。
    const out = this.replyRid !== null && msg.rid === undefined ? { ...msg, rid: this.replyRid } : msg;
    this.messages.emit(out);
  }

  private setStatus(next: TransportStatus): void {
    if (this.status === next) return;
    this.status = next;
    this.statuses.emit(next);
  }

  private startTelemetry(): void {
    if (this.timer !== null) return;
    this.clockMs = 0;
    this.lastTickWall = Date.now();
    this.timer = setInterval(() => {
      this.tick();
    }, FRAME_MS);
    // 立刻先来一帧，避免 UI 空窗
    this.tick();
  }

  private stopTelemetry(): void {
    if (this.timer !== null) {
      clearInterval(this.timer);
      this.timer = null;
    }
  }

  private tick(): void {
    const now = Date.now();
    const dt = Math.min(250, now - this.lastTickWall);
    this.lastTickWall = now;

    if (this.holdMs !== null) {
      this.clockMs = this.holdMs;
      this.holdMs = null;
    } else {
      this.clockMs = (this.clockMs + dt * this.speed) % (AUTONOMOUS_DURATION_MS + 1);
    }

    const s = sampleTrace(MOCK_TRACE, this.clockMs);
    const info = nodeAt(this.clockMs);

    // 禁区判定
    const activeZones = MOCK_PROGRAM.allyZones.filter(
      (z) => this.clockMs >= z.startMs && this.clockMs <= z.endMs,
    );
    const inForbidden = activeZones.some((z) => pointInPoly(z.poly, s.x, s.y));

    const trail: [number, number][] = [];
    for (let i = 12; i >= 0; i -= 1) {
      const t = sampleTrace(MOCK_TRACE, this.clockMs - i * 250);
      trail.push([round2(t.x), round2(t.y)]);
    }

    this.emit({
      type: 'telemetry',
      ms: Math.round(this.clockMs),
      x: round2(s.x),
      y: round2(s.y),
      heading: round3(s.heading),
      state: info.state,
      nodeId: info.nodeId,
      shots: info.shots,
      cycles: info.cycles,
      inForbidden,
      zones: activeZones.map((z) => z.name).join(', '),
      queue: info.nodeId === 'n13' ? '' : nextQueue(info.nodeId),
      remainingMs: Math.max(0, AUTONOMOUS_DURATION_MS - Math.round(this.clockMs)),
      trail,
    });
  }

  private startCalib(): void {
    this.stopCalibTimer();
    this.calibSamples = [];
    this.calibStartMs = this.clockMs;
    this.emit({ type: 'calib.status', recording: true, samples: 0, elapsedMs: 0 });
    this.calibTimer = setInterval(() => {
      const s = sampleTrace(MOCK_TRACE, this.clockMs);
      this.calibSamples.push(toPose(s));
      this.emit({
        type: 'calib.status',
        recording: true,
        samples: this.calibSamples.length,
        elapsedMs: this.clockMs - this.calibStartMs,
      });
    }, 200);
  }

  private stopCalibTimer(): void {
    if (this.calibTimer !== null) {
      clearInterval(this.calibTimer);
      this.calibTimer = null;
    }
  }
}

// ============================================================ 工具

function cloneJson<T>(v: T): T {
  return JSON.parse(JSON.stringify(v)) as T;
}

function round2(v: number): number {
  return Math.round(v * 100) / 100;
}

function round3(v: number): number {
  return Math.round(v * 1000) / 1000;
}

function toPose(s: { x: number; y: number; heading: number }): {
  x: number;
  y: number;
  heading: number;
} {
  return { x: round2(s.x), y: round2(s.y), heading: round3(s.heading) };
}

/** 程序名 → 稳定假 hash（前端只用来判断 trace 是否对得上） */
function hashProgram(name: string): string {
  let h = 2166136261;
  for (let i = 0; i < name.length; i += 1) {
    h ^= name.charCodeAt(i);
    h = Math.imul(h, 16777619);
  }
  return `mock-${(h >>> 0).toString(16)}`;
}

/** 当前节点之后的队列（纯展示） */
function nextQueue(nodeId: string): string {
  const order = ['n1', 'n2', 'n3', 'n4', 'n5', 'n6', 'n7', 'n8', 'n9', 'n10', 'n11', 'n12', 'n13'];
  const i = order.indexOf(nodeId);
  return i < 0 ? '' : order.slice(i + 1, i + 4).join(',');
}

/** 假 Java 源码（UI 预览用；真生成在机器人端 JavaGenerator） */
function fakeJava(program: AutoProgram): string {
  const lines: string[] = [];
  lines.push(`// 由 Auto Editor 生成（mock）`);
  lines.push(`// program: ${program.name} / team: ${program.teamColor}`);
  lines.push(`package org.firstinspires.ftc.teamcode.Auto.Generated;`);
  lines.push('');
  lines.push(`public final class ${'GeneratedAuto'} {`);
  lines.push(`    public static final int AUTONOMOUS_DURATION_MS = ${AUTONOMOUS_DURATION_MS};`);
  for (const n of program.nodes.filter((x) => x.lane === 'robot')) {
    lines.push(`    // ${n.id}: ${n.action} @ ${n.t.start}ms +${n.t.dur}ms (${n.t.durKind})`);
  }
  lines.push('}');
  return lines.join('\n');
}

// ============================================================ 导出给 index.ts

export { MOCK_REGISTRY, MOCK_PROGRAM, MOCK_TRACE };
