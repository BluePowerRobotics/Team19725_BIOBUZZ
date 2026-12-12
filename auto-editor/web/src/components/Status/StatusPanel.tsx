/**
 * 自动程序状态展示器（README §3.4）。
 *
 * 四件事里的三件在这一组件里：
 * 1. **实时状态机视图** —— 把 `program.nodes`（机器人泳道）排成一列，当前 `nodeId`
 *    脉冲高亮、已走过节点灰化打勾、未到达节点常态；每行显示名称与「已耗时 / 预算」；
 * 2. **顶部指标卡** —— `elapsed` / `remaining`（进度条，剩余 < 3s 变红）、`shots`、
 *    `cycles`、`inForbidden`（红闪）、`zones`；
 * 3. **当前 gate** —— `auto.gate` 文本。
 *
 * 数据来源是 20Hz 的 `TelemetryMsg`（CONTRACT §4.2），字段全部是字符串或数值，直接展示。
 */

import { useMemo } from 'react';
import type { ReactElement } from 'react';
import type { AutoProgram, ProgramNode } from '../../model/ir';
import { AUTONOMOUS_DURATION_MS, DUR_KIND_LABEL, nodeEnd } from '../../model/ir';
import type { TelemetryMsg } from '../../transport';
import { PARK_TIME_THRESHOLD_MS } from '../../model/fieldGeometry';
import './StatusPanel.css';

export interface StatusPanelProps {
  /** 最新的实时帧；`null` = 还没收到数据 */
  frame: TelemetryMsg | null;
  /** 当前程序（用来画状态机节点列） */
  program: AutoProgram;
  /** 可选：覆盖「当前节点」（回放模式下由时间轴反推） */
  currentNodeId?: string | null;
  /** 是否处于回放模式（标题会变） */
  replay?: boolean;
  /** 额外的 CSS 类名 */
  className?: string;
}

/** 节点的预算来源标签 */
function budgetText(node: ProgramNode): string {
  const kind = DUR_KIND_LABEL[node.t.durKind] ?? node.t.durKind;
  if (node.t.dur <= 0) return kind;
  return `${kind} ${(node.t.dur / 1000).toFixed(1)}s`;
}

/** 进度条百分比（0..100） */
function pctOf(used: number, total: number): number {
  if (total <= 0) return 0;
  const r = (used / total) * 100;
  return r < 0 ? 0 : r > 100 ? 100 : r;
}

/**
 * 状态展示器。
 */
export function StatusPanel(props: StatusPanelProps): ReactElement {
  const { frame, program, currentNodeId, replay = false, className } = props;

  /** 机器人泳道节点（按 time.start 升序） */
  const nodes = useMemo<ProgramNode[]>(
    () => program.nodes.filter((n) => n.lane === 'robot').slice().sort((a, b) => a.t.start - b.t.start),
    [program],
  );

  const elapsed = frame?.ms ?? 0;
  const remaining = frame !== null ? Math.max(0, AUTONOMOUS_DURATION_MS - elapsed) : AUTONOMOUS_DURATION_MS;
  const urgent = remaining < PARK_TIME_THRESHOLD_MS;

  // 「当前节点」优先用外部指定（回放），否则用遥测里的 nodeId
  const activeId = currentNodeId !== undefined ? currentNodeId : frame?.nodeId ?? null;

  // 已走过的判定基准时刻：实时看遥测 ms，回放看回放时刻
  const cursorMs = frame?.ms ?? 0;
  const activeIndex = nodes.findIndex((n) => n.id === activeId);

  /** 当前节点已耗时 */
  const activeElapsed = useMemo(() => {
    if (activeIndex < 0) return 0;
    const node = nodes[activeIndex];
    if (node === undefined) return 0;
    return Math.max(0, Math.min(node.t.dur, cursorMs - node.t.start));
  }, [activeIndex, nodes, cursorMs]);

  /**
   * 「当前 gate」：`auto.gate` 在上位机里是「当前等待的条件及真假」。
   * 前端拿不到 evaluator 的实时真假，所以这里展示**当前节点所有 gate 出边的 guard 文本**，
   * 这就是此刻真正在等的东西（`auto.cycles >= 2` 这类）。
   */
  const gateText = useMemo(() => {
    if (activeIndex < 0) return '—';
    const node = nodes[activeIndex];
    if (node === undefined) return '—';
    const guards = node.out
      .filter((e) => e.kind === 'gate')
      .map((e) => e.guard ?? `→ ${e.to}`);
    if (guards.length === 0) return '—（无 gate 出边）';
    return guards.join('  |  ');
  }, [activeIndex, nodes]);

  return (
    <div className={`status-panel${className === undefined ? '' : ` ${className}`}`}>
      {/* ---------- 顶部指标卡 ---------- */}
      <div className="sp-metrics">
        <div className="sp-metric sp-metric--wide">
          <div className="sp-metric-label">
            {replay ? '回放时刻' : '已用时间'}
            <span className="sp-metric-value">
              {(elapsed / 1000).toFixed(2)}
              <span className="sp-unit">s</span>
            </span>
          </div>
          <div className="sp-progress" role="progressbar" aria-valuemin={0} aria-valuemax={AUTONOMOUS_DURATION_MS} aria-valuenow={elapsed}>
            <div className="sp-progress-fill" style={{ width: `${pctOf(elapsed, AUTONOMOUS_DURATION_MS)}%` }} />
          </div>
        </div>

        <div className={`sp-metric${urgent ? ' sp-metric--urgent' : ''}`}>
          <div className="sp-metric-label">剩余</div>
          <div className="sp-metric-value">
            {(remaining / 1000).toFixed(2)}
            <span className="sp-unit">s</span>
          </div>
        </div>

        <div className="sp-metric">
          <div className="sp-metric-label">发射</div>
          <div className="sp-metric-value sp-metric-value--mono">{frame?.shots ?? '—'}</div>
        </div>

        <div className="sp-metric">
          <div className="sp-metric-label">循环</div>
          <div className="sp-metric-value">{frame?.cycles ?? '—'}</div>
        </div>

        <div className={`sp-metric${frame?.inForbidden === true ? ' sp-metric--forbidden' : ''}`}>
          <div className="sp-metric-label">禁区内</div>
          <div className="sp-metric-value">{frame === null ? '—' : frame.inForbidden ? '是' : '否'}</div>
        </div>

        <div className="sp-metric sp-metric--wide">
          <div className="sp-metric-label">禁区</div>
          <div className={`sp-metric-text${frame?.zones === '' ? ' dim' : ''}`}>
            {frame === null || frame.zones === '' ? '无' : frame.zones}
          </div>
        </div>

        <div className="sp-metric sp-metric--wide">
          <div className="sp-metric-label">当前 gate</div>
          <div className="sp-metric-text sp-metric-text--mono" title={gateText}>
            {gateText}
          </div>
        </div>

        {frame?.state !== undefined && frame.state !== '' ? (
          <div className="sp-metric sp-metric--wide">
            <div className="sp-metric-label">状态机</div>
            <div className="sp-metric-text sp-metric-text--mono">{frame.state}</div>
          </div>
        ) : null}
      </div>

      {/* ---------- 状态机节点列 ---------- */}
      <div className="sp-nodes-head">
        <span className="sp-nodes-title">状态机</span>
        <span className="sp-nodes-count">
          {activeIndex >= 0 ? `${activeIndex + 1} / ${nodes.length}` : `— / ${nodes.length}`}
        </span>
      </div>

      <ol className="sp-nodes">
        {nodes.map((node, i) => {
          const isActive = node.id === activeId;
          const isDone = activeIndex >= 0 ? i < activeIndex : nodeEnd(node) <= cursorMs;
          const cls = [
            'sp-node',
            isActive ? 'sp-node--active' : '',
            isDone ? 'sp-node--done' : '',
            !isActive && !isDone ? 'sp-node--future' : '',
          ]
            .filter((c) => c !== '')
            .join(' ');

          // 该节点已耗时（激活时用 cursorMs 算，走完的用满预算）
          const spent = isActive ? activeElapsed : isDone ? node.t.dur : 0;
          const spentPct = pctOf(spent, node.t.dur);

          return (
            <li key={node.id} className={cls}>
              <span className="sp-node-mark" aria-hidden="true">
                {isDone ? '✓' : isActive ? '▶' : '·'}
              </span>
              <div className="sp-node-main">
                <div className="sp-node-line1">
                  <span className="sp-node-name">{node.title ?? node.action}</span>
                  <span className="sp-node-id mono">{node.id}</span>
                </div>
                <div className="sp-node-line2">
                  <span className="sp-node-action">{node.action}</span>
                  <span className="sp-node-budget">
                    {(spent / 1000).toFixed(1)}s / {budgetText(node)}
                  </span>
                </div>
                <div className="sp-node-bar">
                  <div
                    className={`sp-node-bar-fill${isActive ? ' is-active' : ''}${isDone ? ' is-done' : ''}`}
                    style={{ width: `${isDone ? 100 : spentPct}%` }}
                  />
                </div>
              </div>
            </li>
          );
        })}
        {nodes.length === 0 ? <li className="sp-nodes-empty">程序里没有机器人泳道节点</li> : null}
      </ol>
    </div>
  );
}

export default StatusPanel;
