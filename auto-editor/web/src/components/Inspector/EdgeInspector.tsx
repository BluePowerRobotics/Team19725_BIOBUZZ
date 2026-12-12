/**
 * 边检查器 —— 选中一条边时右侧栏的内容。
 *
 * 边没有独立 id，选择态是「起点节点 id + out 下标」，所有写操作都通过
 * `store.updateEdge(from, index, patch)`。
 *
 * 允许改的三样东西（`model/ir.Edge`）：
 * - `kind`  onDone / timeout / gate
 * - `ms`    仅 timeout 有意义（超时毫秒）
 * - `guard` 仅 gate 有意义（守卫表达式，实时用 `validateExpr` 校验）
 */

import { useEffect, useRef, useState, type ReactElement } from 'react';
import { EDGE_KIND_LABEL, type Edge, type EdgeKind } from '../../model/ir';
import { validateExpr } from '../../model/expr';
import { useEditor } from '../../store/editor';
import { fmtMs } from '../shared/format';

/** 新建 timeout 边的默认毫秒（与 mock 里的 5000ms 对齐） */
const DEFAULT_TIMEOUT_MS = 5000;

/** 表达式草稿：允许非法中间态，失焦或允许时写回 */
function useGuardDraft(external: string): [string, (s: string) => void] {
  const [draft, setDraft] = useState(external);
  const last = useRef(external);
  useEffect(() => {
    if (external !== last.current) {
      last.current = external;
      setDraft(external);
    }
  }, [external]);
  return [draft, setDraft];
}

export default function EdgeInspector(): ReactElement {
  const { selectedEdge, program, updateEdge, deleteEdge, selectNode } = useEditor();
  if (selectedEdge === undefined) return <div className="insp-empty">未选中边</div>;

  const { from, index, edge } = selectedEdge;
  const toNode = program.nodes.find((n) => n.id === edge.to);

  return (
    <div className="insp-sections">
      <section className="insp-section">
        <div className="insp-head">
          <span className="insp-id mono">边 #{index}</span>
          <button
            type="button"
            className="btn btn--sm btn--danger insp-head-right"
            title="删除这条边"
            onClick={() => {
              deleteEdge(from.id, index);
            }}
          >
            删除
          </button>
        </div>

        <div className="insp-edge-path mono">
          <button
            type="button"
            className="insp-link"
            title="选中起点节点"
            onClick={() => {
              selectNode(from.id);
            }}
          >
            {from.id}
          </button>
          <span className="faint"> → </span>
          <button
            type="button"
            className="insp-link"
            title="选中终点节点"
            onClick={() => {
              selectNode(edge.to);
            }}
          >
            {edge.to}
          </button>
          <span className="faint"> ({toNode?.action ?? '悬空'})</span>
        </div>
      </section>

      <section className="insp-section">
        <div className="insp-section-title">类型</div>
        <div className="insp-segmented insp-segmented--wide">
          {(['onDone', 'timeout', 'gate'] as EdgeKind[]).map((k) => (
            <button
              key={k}
              type="button"
              className={edge.kind === k ? 'is-active' : ''}
              title={KIND_HINT[k]}
              onClick={() => {
                if (edge.kind === k) return;
                updateEdge(from.id, index, defaultsFor(k, edge));
              }}
            >
              {EDGE_KIND_LABEL[k]}
            </button>
          ))}
        </div>
        <div className="insp-doc">{KIND_HINT[edge.kind]}</div>
      </section>

      {edge.kind === 'timeout' ? (
        <section className="insp-section">
          <div className="insp-section-title">超时毫秒</div>
          <div className="insp-row">
            <input
              className="insp-input mono"
              type="number"
              min={1}
              step={100}
              value={edge.ms ?? DEFAULT_TIMEOUT_MS}
              onChange={(e) => {
                const n = Math.round(Number(e.target.value));
                if (!Number.isFinite(n)) return;
                updateEdge(from.id, index, { ms: Math.max(1, n) });
              }}
            />
            <span className="faint mono">{fmtMs(edge.ms ?? DEFAULT_TIMEOUT_MS)}</span>
          </div>
          <div className="insp-meta faint">
            从起点节点开始执行算起；与 <span className="mono">完成</span> 边是 <b>OR</b> 关系 —— 谁先成立走谁。
          </div>
        </section>
      ) : null}

      {edge.kind === 'gate' ? <GuardField from={from.id} index={index} guard={edge.guard ?? ''} /> : null}

      {edge.kind === 'onDone' ? (
        <section className="insp-section">
          <div className="insp-doc">
            默认边：起点动作 <b>完成</b> 后跳到终点。同一条边不需要额外参数。
          </div>
        </section>
      ) : null}

      <section className="insp-section">
        <div className="insp-section-title">备注标签</div>
        <input
          className="insp-input"
          value={edge.label ?? ''}
          placeholder="（可选，会画在边上）"
          onChange={(e) => {
            const v = e.target.value;
            updateEdge(from.id, index, { label: v === '' ? undefined : v });
          }}
        />
      </section>
    </div>
  );
}

/** gate 边的守卫表达式输入（实时校验） */
function GuardField({ from, index, guard }: { from: string; index: number; guard: string }): ReactElement {
  const updateEdge = useEditor().updateEdge;
  const [draft, setDraft] = useGuardDraft(guard);
  const err = draft.trim() === '' ? '表达式为空（这条边会被视为停用）' : validateExpr(draft);

  return (
    <section className={`insp-section${err !== null && draft.trim() !== '' ? ' has-error' : ''}`}>
      <div className="insp-section-title">条件表达式</div>
      <textarea
        className={`insp-input insp-textarea mono${err !== null && draft.trim() !== '' ? ' is-invalid' : ''}`}
        value={draft}
        rows={2}
        spellCheck={false}
        placeholder="auto.cycles >= 2"
        onChange={(e) => {
          const v = e.target.value;
          setDraft(v);
          updateEdge(from, index, { guard: v === '' ? undefined : v });
        }}
      />
      {err !== null ? <div className="insp-param-error">{err}</div> : null}
      <div className="insp-meta faint">
        可用信号：<span className="mono">auto.*</span>、<span className="mono">@prev.*</span>；支持
        <span className="mono"> &gt;= &amp;&amp; || !</span> 与 <span className="mono">min/max/clamp</span>。
      </div>
    </section>
  );
}

/** 各边类型的语义说明（切换时给用户看） */
const KIND_HINT: Record<EdgeKind, string> = {
  onDone: '起点动作完成即跳转（默认边）',
  timeout: '起点动作超时后跳转（琥珀色虚线）',
  gate: '条件成立即跳转（紫色虚线，需表达式）',
};

/** 切换 kind 时的字段清理：避免留下对当前 kind 无意义的字段 */
function defaultsFor(kind: EdgeKind, edge: Edge): Partial<Edge> {
  if (kind === 'timeout') {
    return { kind, ms: edge.ms ?? DEFAULT_TIMEOUT_MS };
  }
  if (kind === 'gate') {
    return { kind, guard: edge.guard ?? 'auto.cycles >= 2' };
  }
  return { kind };
}
