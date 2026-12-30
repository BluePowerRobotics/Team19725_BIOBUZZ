/**
 * Program timeline view model.
 *
 * `motion.followPath` nodes are drawn as one block each in the dedicated path
 * lane. The block's start/end comes from the node's optional `startMs`/
 * `endMs` fields; when those are absent the model estimates a sequential
 * window from the node order and the path's geometry (pp.ts estimate). Only
 * path blocks are draggable. Other nodes are grouped by action category into
 * display-only lanes.
 */
import { buildPathTimeline } from '../ir/pp';
import type { ActionDescriptor, NodeSpec, ParamValue, ProgramDoc } from '../ir/types';

export const TIMELINE_MS = 30_000;
export const MIN_BLOCK_MS = 200;
export const SNAP_MS = 100;

export interface TimelineSegment {
  name: string;
  /** ms within the path's own estimated horizon. */
  startMs: number;
  durationMs: number;
}

export interface TimelineBlock {
  nodeId: string;
  label: string;
  action: string;
  category: string;
  laneKey: string;
  laneLabel: string;
  startMs: number;
  endMs: number;
  editable: boolean;
  pathId?: string;
  /** Segments of the referenced path, in the path's own timeline. */
  segments?: TimelineSegment[];
  segmentHorizonMs?: number;
}

export interface TimelineLane {
  key: string;
  label: string;
  blocks: TimelineBlock[];
}

export interface ProgramTimeline {
  horizonMs: number;
  lanes: TimelineLane[];
  pathBlocks: TimelineBlock[];
}

const CATEGORY_LABELS: Record<string, string> = {
  Motion: '运动',
  Score: '发射',
  Intake: '集球',
  Utility: '工具',
  System: '系统',
};

export function categoryLabel(category: string): string {
  return CATEGORY_LABELS[category] ?? category ?? '其它';
}

export function resolveArg(
  program: ProgramDoc,
  node: NodeSpec,
  argName: string,
  actions: Map<string, ActionDescriptor>,
): unknown {
  const raw = node.args?.[argName];
  if (raw === undefined) {
    const spec = actions.get(node.action)?.params.find((p) => p.name === argName);
    if (!spec) return undefined;
    if (spec.ref === 'pose' || spec.ref === 'path') return undefined;
    return spec.default;
  }
  if (raw && typeof raw === 'object' && '$param' in raw) {
    const name = (raw as { $param?: string }).$param;
    if (!name) return undefined;
    const value = program.paramValues?.[name];
    if (value !== undefined) return value;
    return program.params?.find((p) => p.name === name)?.default;
  }
  if (raw && typeof raw === 'object') return undefined;
  return raw;
}

function numberArg(
  program: ProgramDoc,
  node: NodeSpec,
  argName: string,
  actions: Map<string, ActionDescriptor>,
): number | null {
  const value = resolveArg(program, node, argName, actions);
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}

function stringArg(
  program: ProgramDoc,
  node: NodeSpec,
  argName: string,
  actions: Map<string, ActionDescriptor>,
): string | null {
  const value = resolveArg(program, node, argName, actions);
  return typeof value === 'string' && value.length > 0 ? value : null;
}

function estimateNodeDuration(
  program: ProgramDoc,
  node: NodeSpec,
  actions: Map<string, ActionDescriptor>,
): number {
  switch (node.action) {
    case 'wait': {
      const seconds = numberArg(program, node, 'seconds', actions);
      return Math.max(100, Math.min(120_000, (seconds ?? 1) * 1000));
    }
    case 'intake.eat': {
      const seconds = numberArg(program, node, 'seconds', actions);
      return Math.max(100, Math.min(30_000, (seconds ?? 1.5) * 1000));
    }
    case 'score.cycle': {
      const hold = numberArg(program, node, 'holdSec', actions) ?? 1.5;
      const pre = numberArg(program, node, 'preSpinSec', actions) ?? 0.5;
      const shots = numberArg(program, node, 'shotCount', actions) ?? 4;
      const gap = numberArg(program, node, 'gapSec', actions) ?? 0.35;
      return Math.max(200, Math.min(30_000, (pre + hold + Math.max(0, shots - 1) * gap) * 1000));
    }
    case 'motion.followPath': {
      const pathId = stringArg(program, node, 'path', actions);
      const doc = pathId ? program.paths[pathId] : undefined;
      if (doc) {
        try {
          return Math.max(200, Math.min(TIMELINE_MS, buildPathTimeline(doc).horizonMs));
        } catch {
          return 2000;
        }
      }
      return 2500;
    }
    case 'motion.goTo': {
      const speed = numberArg(program, node, 'maxWheelVel', actions) ?? 40;
      return Math.max(400, Math.min(15_000, 1000 + (40 / Math.max(1, speed)) * 500));
    }
    case 'system.stop':
      return 200;
    default: {
      const timeout = typeof node.timeoutMs === 'number' && node.timeoutMs > 0 ? node.timeoutMs : null;
      return Math.max(400, Math.min(timeout ?? 1200, 6000));
    }
  }
}

/** Reachable nodes in traversal order, then any remaining nodes in array order. */
export function orderedNodeIds(program: ProgramDoc): string[] {
  const byId = new Map(program.nodes.map((n) => [n.id, n]));
  const order: string[] = [];
  const seen = new Set<string>();
  const queue: string[] = [];
  if (program.entry && byId.has(program.entry)) queue.push(program.entry);
  for (const node of program.nodes) {
    if (!seen.has(node.id) && !queue.includes(node.id)) queue.push(node.id);
  }
  for (let i = 0; i < queue.length; i++) {
    const id = queue[i]!;
    if (seen.has(id) || !byId.has(id)) continue;
    seen.add(id);
    order.push(id);
    for (const edge of program.edges ?? []) {
      if (edge.from === id && !seen.has(edge.to) && byId.has(edge.to) && !queue.includes(edge.to)) queue.push(edge.to);
    }
  }
  return order;
}

function clampWindow(startMs: number, endMs: number): { startMs: number; endMs: number } {
  let start = Math.round(startMs);
  let end = Math.round(endMs);
  if (!Number.isFinite(start)) start = 0;
  if (!Number.isFinite(end)) end = start + MIN_BLOCK_MS;
  const duration = Math.max(MIN_BLOCK_MS, end - start);
  if (start < 0) start = 0;
  if (start + duration > TIMELINE_MS) start = Math.max(0, TIMELINE_MS - duration);
  end = Math.min(TIMELINE_MS, Math.max(start + MIN_BLOCK_MS, start + duration));
  if (end <= start) start = Math.max(0, end - MIN_BLOCK_MS);
  return { startMs: start, endMs: end };
}

export function makeProgramTimeline(program: ProgramDoc, actionsList: ActionDescriptor[]): ProgramTimeline {
  const actions = new Map(actionsList.map((a) => [a.id, a]));
  const byId = new Map(program.nodes.map((n) => [n.id, n]));
  const order = orderedNodeIds(program);
  const laneMap = new Map<string, TimelineLane>();
  const pathLane: TimelineLane = { key: 'path', label: '路径', blocks: [] };
  laneMap.set('path', pathLane);
  const ensureLane = (category: string): TimelineLane => {
    const key = category || 'Other';
    let lane = laneMap.get(key);
    if (!lane) {
      lane = { key, label: categoryLabel(key), blocks: [] };
      laneMap.set(key, lane);
    }
    return lane;
  };
  let cursor = 0;
  const pathBlocks: TimelineBlock[] = [];

  for (const id of order) {
    const node = byId.get(id);
    if (!node) continue;
    const desc = actions.get(node.action);
    const category = desc?.category ?? 'Other';
    const estimatedDuration = estimateNodeDuration(program, node, actions);
    const hasStart = typeof node.startMs === 'number' && Number.isFinite(node.startMs);
    const hasEnd = typeof node.endMs === 'number' && Number.isFinite(node.endMs);
    let start = hasStart ? (node.startMs as number) : cursor;
    let end = hasEnd ? (node.endMs as number) : start + estimatedDuration;
    if (end <= start) end = start + MIN_BLOCK_MS;
    const clamped = clampWindow(start, end);
    start = clamped.startMs;
    end = clamped.endMs;

    if (node.action === 'motion.followPath') {
      const pathId = stringArg(program, node, 'path', actions) ?? undefined;
      const pathDoc = pathId ? program.paths[pathId] : undefined;
      let segments: TimelineSegment[] | undefined;
      let segmentHorizonMs: number | undefined;
      let label = `路径 ${pathId ?? '（未绑定）'}`;
      if (pathDoc) {
        try {
          const model = buildPathTimeline(pathDoc);
          segmentHorizonMs = model.horizonMs;
          segments = model.lanes.map((lane) => ({
            name: lane.name,
            startMs: lane.startMs,
            durationMs: lane.durationMs,
          }));
          if (model.lanes.length > 0) label = `路径 ${pathId} · ${model.lanes.length} 段`;
        } catch {
          segments = undefined;
        }
      }
      const block: TimelineBlock = {
        nodeId: node.id,
        label,
        action: node.action,
        category,
        laneKey: 'path',
        laneLabel: '路径',
        startMs: start,
        endMs: end,
        editable: true,
        pathId,
        segments,
        segmentHorizonMs,
      };
      pathLane.blocks.push(block);
      pathBlocks.push(block);
    } else {
      const lane = ensureLane(category);
      lane.blocks.push({
        nodeId: node.id,
        label: desc?.title ?? node.action,
        action: node.action,
        category,
        laneKey: lane.key,
        laneLabel: lane.label,
        startMs: start,
        endMs: end,
        editable: false,
      });
    }
    if (end > cursor) cursor = end;
  }

  return { horizonMs: TIMELINE_MS, lanes: [...laneMap.values()], pathBlocks };
}

export type DragMode = 'move' | 'start' | 'end';

/** Pure drag maths used by the lane UI and its tests. */
export function applyWindowDrag(
  startMs: number,
  endMs: number,
  mode: DragMode,
  deltaMs: number,
  snapMs = SNAP_MS,
): { startMs: number; endMs: number } {
  const snap = (v: number) => Math.round(v / snapMs) * snapMs;
  let start = startMs;
  let end = endMs;
  if (mode === 'move') {
    const duration = Math.max(MIN_BLOCK_MS, endMs - startMs);
    start = snap(startMs + deltaMs);
    if (start < 0) start = 0;
    if (start + duration > TIMELINE_MS) start = Math.max(0, TIMELINE_MS - duration);
    end = start + duration;
  } else if (mode === 'start') {
    start = snap(startMs + deltaMs);
    start = Math.max(0, Math.min(start, endMs - MIN_BLOCK_MS));
  } else {
    end = snap(endMs + deltaMs);
    end = Math.min(TIMELINE_MS, Math.max(end, startMs + MIN_BLOCK_MS));
  }
  return { startMs: Math.max(0, start), endMs: Math.min(TIMELINE_MS, end) };
}
