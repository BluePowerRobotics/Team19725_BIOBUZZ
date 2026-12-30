import { useMemo, useState } from 'react';
import type { EdgeSpec, EdgeWhen, ProgramDoc } from '../ir/types';
import { useStudio, useStudioStore } from '../store/StudioContext';
import { EMPTY_EDGE_MESSAGE } from './labels';
import { DraftNumber, DraftText, Empty } from './controls';

const WHEN_LABELS: Record<EdgeWhen, string> = {
  ON_DONE: 'ON_DONE · 完成',
  ON_TIMEOUT: 'ON_TIMEOUT · 超时',
  GATE: 'GATE · 条件',
};

function NodeList({ program }: { program: ProgramDoc }) {
  const store = useStudioStore();
  const state = useStudio();
  return (
    <div className="node-list">
      {program.nodes.length === 0 && <Empty>还没有节点。从左侧动作面板点选添加。</Empty>}
      {program.nodes.map((node, index) => {
        const desc = state.registry.find((a) => a.id === node.action);
        const isSelected = state.selectedNodeId === node.id;
        const isEntry = program.entry === node.id;
        return (
          <div
            key={`${node.id}-${index}`}
            className={`node-row ${isSelected ? 'selected' : ''}`}
            onClick={() => store.selectNode(node.id)}
          >
            <button
              className={`entry-dot ${isEntry ? 'on' : ''}`}
              title={isEntry ? '当前入口节点' : '设为入口'}
              onClick={(event) => {
                event.stopPropagation();
                store.setEntry(node.id);
              }}
            >
              {isEntry ? '▶' : '○'}
            </button>
            <span className="node-order">{index + 1}</span>
            <DraftText
              className="node-id-input"
              value={node.id}
              mono
              onCommit={(value) => {
                if (value.trim() && value !== node.id) store.updateNode(node.id, { id: value.trim() });
              }}
              onClick={(event) => event.stopPropagation()}
            />
            <span className="node-arrow">→</span>
            <select
              className="input action-select"
              value={node.action}
              title={desc?.description ?? node.action}
              onClick={(event) => event.stopPropagation()}
              onChange={(event) => store.updateNodeAction(node.id, event.target.value)}
            >
              {!desc && node.action && <option value={node.action}>{node.action}（未知动作）</option>}
              {state.registry.map((action) => (
                <option key={action.id} value={action.id}>
                  {action.title} · {action.id}
                </option>
              ))}
            </select>
            <label className="inline-timeout" onClick={(event) => event.stopPropagation()}>
              <span>超时</span>
              <DraftNumber
                value={node.timeoutMs ?? null}
                placeholder="—"
                min={1}
                step={100}
                onCommit={(value) => store.updateNode(node.id, { timeoutMs: Math.max(1, Math.round(value)) })}
                onEmpty={() => store.updateNode(node.id, { timeoutMs: undefined })}
                title="timeoutMs（正毫秒；留空表示无超时）"
              />
              <span className="unit">ms</span>
            </label>
            <button
              className="btn btn-ghost btn-small danger"
              title="删除节点"
              onClick={(event) => {
                event.stopPropagation();
                if (window.confirm(`删除节点 ${node.id}？`)) store.deleteNode(node.id);
              }}
            >
              删除
            </button>
          </div>
        );
      })}
    </div>
  );
}

function GraphView({ program }: { program: ProgramDoc }) {
  const store = useStudioStore();
  const state = useStudio();
  const layout = useMemo(() => {
    const ids = program.nodes.map((n) => n.id);
    const depth = new Map<string, number>();
    if (ids.includes(program.entry)) depth.set(program.entry, 0);
    // Relax edge levels a bounded number of times so cycles cannot loop forever.
    for (let pass = 0; pass < ids.length; pass++) {
      let changed = false;
      for (const edge of program.edges) {
        if (!depth.has(edge.from) || !ids.includes(edge.from) || !ids.includes(edge.to)) continue;
        const next = (depth.get(edge.from) ?? 0) + 1;
        if (!depth.has(edge.to) || next > (depth.get(edge.to) ?? 0)) {
          depth.set(edge.to, Math.min(next, ids.length));
          changed = true;
        }
      }
      if (!changed) break;
    }
    const levels = new Map<number, string[]>();
    for (const id of ids) {
      const level = depth.get(id) ?? 0;
      const list = levels.get(level) ?? [];
      list.push(id);
      levels.set(level, list);
    }
    const sorted = [...levels.keys()].sort((a, b) => a - b);
    const maxCount = Math.max(1, ...sorted.map((level) => levels.get(level)!.length));
    const width = Math.max(520, 60 + sorted.length * 230);
    const height = Math.max(220, 60 + maxCount * 96);
    const positions = new Map<string, { x: number; y: number }>();
    for (const level of sorted) {
      const list = levels.get(level)!;
      const column = sorted.indexOf(level);
      list.forEach((id, row) => {
        const offset = (maxCount - list.length) * 44;
        positions.set(id, { x: 30 + column * 230, y: 34 + offset + row * 88 });
      });
    }
    return { width, height, positions };
  }, [program]);

  return (
    <div className="graph-wrap">
      <svg
        className="graph"
        width={layout.width}
        height={layout.height}
        viewBox={`0 0 ${layout.width} ${layout.height}`}
        role="img"
        aria-label="程序节点图"
      >
        <defs>
          <marker id="edge-arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
            <path d="M 0 0 L 10 5 L 0 10 z" fill="#7c879b" />
          </marker>
          <marker id="edge-arrow-gate" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
            <path d="M 0 0 L 10 5 L 0 10 z" fill="#e7b04b" />
          </marker>
        </defs>
        {program.edges.map((edge, index) => {
          const from = layout.positions.get(edge.from);
          const to = layout.positions.get(edge.to);
          if (!from || !to) return null;
          const x1 = from.x + 180;
          const y1 = from.y + 26;
          const x2 = to.x;
          const y2 = to.y + 26;
          const gate = edge.when === 'GATE';
          const color = gate ? '#e7b04b' : edge.when === 'ON_TIMEOUT' ? '#e07a5f' : '#7c879b';
          const midX = (x1 + x2) / 2;
          const label = gate ? edge.expr || 'GATE' : edge.when === 'ON_TIMEOUT' ? 'TIMEOUT' : '';
          return (
            <g key={`${edge.from}-${edge.to}-${index}`}>
              <path
                d={`M ${x1} ${y1} C ${midX} ${y1}, ${midX} ${y2}, ${x2} ${y2}`}
                fill="none"
                stroke={color}
                strokeWidth={1.6}
                markerEnd={gate ? 'url(#edge-arrow-gate)' : 'url(#edge-arrow)'}
              />
              {label && (
                <text x={midX} y={(y1 + y2) / 2 - 7} textAnchor="middle" fill={color} fontSize="11">
                  {label.length > 18 ? `${label.slice(0, 18)}…` : label}
                </text>
              )}
            </g>
          );
        })}
        {program.nodes.map((node) => {
          const pos = layout.positions.get(node.id);
          if (!pos) return null;
          const desc = state.registry.find((a) => a.id === node.action);
          const selected = state.selectedNodeId === node.id;
          const entry = program.entry === node.id;
          return (
            <g
              key={node.id}
              transform={`translate(${pos.x},${pos.y})`}
              className="graph-node"
              onClick={() => store.selectNode(node.id)}
              onDoubleClick={() => store.setEntry(node.id)}
            >
              <rect
                width="180"
                height="52"
                rx="10"
                fill={selected ? '#243049' : '#161b27'}
                stroke={entry ? '#6ea8fe' : selected ? '#6ea8fe' : '#2b3345'}
                strokeWidth={entry || selected ? 2 : 1}
              />
              <text x="12" y="21" fill="#e8edf7" fontSize="12" fontWeight="600">
                {entry ? '▶ ' : ''}
                {node.id.length > 19 ? `${node.id.slice(0, 19)}…` : node.id}
              </text>
              <text x="12" y="39" fill="#8b97ac" fontSize="11">
                {(desc?.title ?? node.action).slice(0, 22)}
              </text>
            </g>
          );
        })}
      </svg>
    </div>
  );
}

function EdgesEditor({ program }: { program: ProgramDoc }) {
  const store = useStudioStore();
  const state = useStudio();
  const [newEdge, setNewEdge] = useState<EdgeSpec>({ from: '', to: '', when: 'ON_DONE' });
  const nodeIds = program.nodes.map((n) => n.id);
  const from = newEdge.from || state.selectedNodeId || nodeIds[0] || '';
  const to = newEdge.to || nodeIds.find((id) => id !== from) || nodeIds[0] || '';
  const canAdd = nodeIds.length > 0;

  return (
    <div className="edges-editor">
      {program.edges.length === 0 && <Empty>没有边。添加边连接节点，并设置 ON_DONE / ON_TIMEOUT / GATE。</Empty>}
      {program.edges.map((edge, index) => (
        <div className="edge-row" key={index}>
          <select
            className="input"
            value={edge.from}
            onChange={(event) => store.updateEdge(index, { from: event.target.value })}
          >
            {!nodeIds.includes(edge.from) && <option value={edge.from}>{edge.from}（缺失）</option>}
            {nodeIds.map((id) => (
              <option key={id} value={id}>
                {id}
              </option>
            ))}
          </select>
          <span className="node-arrow">→</span>
          <select
            className="input"
            value={edge.to}
            onChange={(event) => store.updateEdge(index, { to: event.target.value })}
          >
            {!nodeIds.includes(edge.to) && <option value={edge.to}>{edge.to}（缺失）</option>}
            {nodeIds.map((id) => (
              <option key={id} value={id}>
                {id}
              </option>
            ))}
          </select>
          <select
            className="input when-select"
            value={edge.when ?? 'ON_DONE'}
            onChange={(event) => {
              const when = event.target.value as EdgeWhen;
              store.updateEdge(index, { when, expr: when === 'GATE' ? edge.expr ?? '' : undefined });
            }}
          >
            {(Object.keys(WHEN_LABELS) as EdgeWhen[]).map((when) => (
              <option key={when} value={when}>
                {WHEN_LABELS[when]}
              </option>
            ))}
          </select>
          {edge.when === 'GATE' ? (
            <input
              className="input expr-input mono"
              placeholder="例如 sensor.red && count < 3"
              value={edge.expr ?? ''}
              onChange={(event) => store.updateEdge(index, { expr: event.target.value })}
            />
          ) : (
            <span className="edge-spacer" />
          )}
          <button
            className="btn btn-ghost btn-small danger"
            title="删除边"
            onClick={() => store.deleteEdge(index)}
          >
            删除
          </button>
        </div>
      ))}
      {canAdd && (
        <div className="edge-row edge-row-new">
          <select
            className="input"
            value={from}
            onChange={(event) => setNewEdge((prev) => ({ ...prev, from: event.target.value }))}
          >
            {nodeIds.map((id) => (
              <option key={id} value={id}>
                {id}
              </option>
            ))}
          </select>
          <span className="node-arrow">→</span>
          <select
            className="input"
            value={to}
            onChange={(event) => setNewEdge((prev) => ({ ...prev, to: event.target.value }))}
          >
            {nodeIds.map((id) => (
              <option key={id} value={id}>
                {id}
              </option>
            ))}
          </select>
          <select
            className="input when-select"
            value={newEdge.when ?? 'ON_DONE'}
            onChange={(event) => {
              const when = event.target.value as EdgeWhen;
              setNewEdge((prev) => ({ ...prev, when, expr: when === 'GATE' ? prev.expr ?? '' : undefined }));
            }}
          >
            {(Object.keys(WHEN_LABELS) as EdgeWhen[]).map((when) => (
              <option key={when} value={when}>
                {WHEN_LABELS[when]}
              </option>
            ))}
          </select>
          {newEdge.when === 'GATE' ? (
            <input
              className="input expr-input mono"
              placeholder="条件表达式（布尔）"
              value={newEdge.expr ?? ''}
              onChange={(event) => setNewEdge((prev) => ({ ...prev, expr: event.target.value }))}
            />
          ) : (
            <span className="edge-spacer" />
          )}
          <button
            className="btn btn-small"
            disabled={!from || !to}
            onClick={() => {
              if (newEdge.when === 'GATE' && !(newEdge.expr ?? '').trim()) {
                store.setError('GATE 边需要条件表达式');
                return;
              }
              const edge: EdgeSpec = { from, to };
              if (newEdge.when && newEdge.when !== 'ON_DONE') edge.when = newEdge.when;
              if (newEdge.when === 'GATE') edge.expr = newEdge.expr ?? '';
              store.addEdge(edge);
              setNewEdge({ from: '', to: '', when: 'ON_DONE' });
            }}
          >
            添加边
          </button>
        </div>
      )}
      {nodeIds.length === 0 && <Empty>{EMPTY_EDGE_MESSAGE}</Empty>}
    </div>
  );
}

export function ProgramEditor() {
  const state = useStudio();
  const [view, setView] = useState<'list' | 'graph' | 'edges'>('list');
  const program = state.program;
  return (
    <div className="editor">
      <div className="editor-tabs">
        {([
          ['list', '节点列表'],
          ['graph', '流程图'],
          ['edges', `边 (${program.edges.length})`],
        ] as const).map(([key, label]) => (
          <button key={key} className={`tab ${view === key ? 'active' : ''}`} onClick={() => setView(key)}>
            {label}
          </button>
        ))}
        <div className="editor-hint">
          入口 <span className="mono">{program.entry || '—'}</span> · {program.nodes.length} 个节点 ·{' '}
          {program.edges.length} 条边
        </div>
      </div>
      {view === 'list' && <NodeList program={program} />}
      {view === 'graph' && <GraphView program={program} />}
      {view === 'edges' && <EdgesEditor program={program} />}
    </div>
  );
}
