import { useEffect, useMemo, useState } from 'react';
import type {
  ActionDescriptor,
  ArgRef,
  ArgValue,
  ParamSpec,
  ParamType,
  ParamValue,
  PickPose,
  ProgramDoc,
  RefKind,
} from '../ir/types';
import { APPLY_MODES, PARAM_TYPES, REF_KINDS } from '../ir/constants';
import { parseParamSpec, paramSpecToJson } from '../ir/paramSpec';
import { ParamControl } from './ParamControls';
import { Badge, DraftNumber, DraftText, Empty, JsonBlock, Panel } from './controls';
import { applyLabel, describeDefault, describeParamRange, paramBadgeText, typeLabel } from './labels';
import { useStudio, useStudioStore } from '../store/StudioContext';
import { copyText, downloadText, readFileText, safeFileName } from './files';

type TabKey = 'node' | 'params' | 'poses' | 'paths' | 'validate' | 'run' | 'pick';

const TABS: Array<[TabKey, string]> = [
  ['node', '节点'],
  ['params', '参数'],
  ['poses', '位姿'],
  ['paths', '路径'],
  ['validate', '校验'],
  ['run', '运行'],
  ['pick', '选点'],
];

function locateInEditor(nodeId?: string, pathId?: string): void {
  window.dispatchEvent(new CustomEvent('auto-studio:show-program', { detail: { nodeId, pathId } }));
}

// ------------------------------------------------------------------ node args

function isRef(value: ArgValue | undefined): value is ArgRef {
  return typeof value === 'object' && value !== null;
}

function refMode(value: ArgValue | undefined): 'literal' | 'param' | 'pose' | 'expr' {
  if (!isRef(value)) return 'literal';
  if ('$param' in value) return 'param';
  if ('$pose' in value) return 'pose';
  return 'expr';
}

function refNames(action: ActionDescriptor | undefined, name: string): ParamSpec | undefined {
  return action?.params.find((param) => param.name === name);
}

function defaultExprFor(type: ParamType, options?: string[] | null): string {
  switch (type) {
    case 'boolean':
      return 'false';
    case 'string':
      return '""';
    case 'enum':
      return JSON.stringify(options?.[0] ?? '');
    default:
      return '0';
  }
}

function ArgEditor({ nodeId, name, spec }: { nodeId: string; name: string; spec: ParamSpec }) {
  const store = useStudioStore();
  const state = useStudio();
  const node = state.program.nodes.find((candidate) => candidate.id === nodeId);
  const value = node?.args[name];
  const mode = spec.ref === 'pose' ? 'pose' : refMode(value);
  const paramChoices = state.program.params.filter((param) =>
    spec.type === 'enum' ? param.type === 'enum' : param.type === spec.type,
  );
  const poseChoices = Object.keys(state.program.poses);
  const pathChoices = Object.keys(state.program.paths);
  const isPathRef = spec.ref === 'path';

  const switchMode = (next: 'literal' | 'param' | 'pose' | 'expr') => {
    if (next === mode) return;
    if (next === 'param') {
      if (paramChoices.length === 0) {
        store.setError(`没有与类型 ${spec.type} 匹配的程序参数可引用`);
        return;
      }
      store.updateNodeArg(nodeId, name, { $param: paramChoices[0]!.name });
      return;
    }
    if (next === 'pose') {
      if (poseChoices.length === 0) {
        store.setError('还没有位姿可引用，请先在“位姿”页记录/新建位姿');
        return;
      }
      store.updateNodeArg(nodeId, name, { $pose: poseChoices[0]! });
      return;
    }
    if (next === 'expr') {
      store.updateNodeArg(nodeId, name, { $expr: defaultExprFor(spec.type, spec.options) });
      return;
    }
    store.updateNodeArg(nodeId, name, spec.default);
  };

  const allowedModes: Array<'literal' | 'param' | 'pose' | 'expr'> =
    spec.ref === 'pose' ? ['pose'] : ['literal', 'param', 'expr'];

  return (
    <div className={`arg-row ${mode === 'literal' ? '' : 'ref'}`}>
      <div className="arg-head">
        <span className="arg-name mono">{name}</span>
        <Badge tone="muted">{typeLabel(spec.type)}</Badge>
        <Badge tone={spec.apply === 'live' ? 'ok' : spec.apply === 'nextNode' ? 'warn' : 'danger'}>
          {paramBadgeText(spec.apply)}
        </Badge>
      </div>
      <div className="arg-meta">
        <span>默认 {describeDefault(spec.default)}</span>
        {describeParamRange(spec) && <span>范围 {describeParamRange(spec)}</span>}
        {spec.description && <span>{spec.description}</span>}
        {spec.ref && spec.ref !== 'none' && <span>ref={spec.ref}</span>}
      </div>
      <div className="arg-edit">
        {allowedModes.length > 1 && (
          <select
            className="input input-compact arg-mode"
            value={mode}
            title="参数值 / 引用方式"
            onChange={(event) => switchMode(event.target.value as 'literal' | 'param' | 'pose' | 'expr')}
          >
            {allowedModes.map((candidate) => (
              <option key={candidate} value={candidate}>
                {candidate === 'literal'
                  ? '字面值'
                  : candidate === 'param'
                    ? '$param 引用参数'
                    : candidate === 'pose'
                      ? '$pose 引用位姿'
                      : '$expr 表达式'}
              </option>
            ))}
          </select>
        )}
        {mode === 'literal' &&
          (isPathRef ? (
            <select
              className="input"
              value={typeof value === 'string' ? value : ''}
              onChange={(event) => {
                if (!event.target.value) store.updateNodeArg(nodeId, name, undefined);
                else store.updateNodeArg(nodeId, name, event.target.value);
              }}
            >
              <option value="">选择路径…</option>
              {pathChoices.map((id) => (
                <option key={id} value={id}>
                  {id}
                </option>
              ))}
            </select>
          ) : (
            <ParamControl
              spec={spec}
              value={isRef(value) || value === undefined ? spec.default : value}
              placeholder={isPathRef ? '路径 id（尚未导入路径）' : undefined}
              onChange={(next) => store.updateNodeArg(nodeId, name, next)}
              onInvalid={(message) => store.setError(`参数 ${name}：${message}，已保留原值`)}
            />
          ))}
        {mode === 'param' && (
          <select
            className="input"
            value={isRef(value) && '$param' in value ? value.$param : ''}
            onChange={(event) => store.updateNodeArg(nodeId, name, { $param: event.target.value })}
          >
            <option value="">选择程序参数…</option>
            {(isRef(value) && '$param' in value && !paramChoices.some((p) => p.name === value.$param) && (
              <option value={value.$param}>{value.$param}（缺失）</option>
            )) ||
              null}
            {paramChoices.map((param) => (
              <option key={param.name} value={param.name}>
                {param.name} · {paramBadgeText(param.apply)}
              </option>
            ))}
          </select>
        )}
        {mode === 'pose' && (
          <select
            className="input"
            value={isRef(value) && '$pose' in value ? value.$pose : ''}
            onChange={(event) => store.updateNodeArg(nodeId, name, { $pose: event.target.value })}
          >
            <option value="">选择位姿…</option>
            {isRef(value) && '$pose' in value && !poseChoices.includes(value.$pose) && (
              <option value={value.$pose}>{value.$pose}（缺失）</option>
            )}
            {poseChoices.map((pose) => (
              <option key={pose} value={pose}>
                {pose}
              </option>
            ))}
          </select>
        )}
        {mode === 'expr' && (
          <DraftText
            value={isRef(value) && '$expr' in value ? value.$expr : ''}
            mono
            placeholder={spec.type === 'boolean' ? '例如 sensor.red && count < 3' : '例如 speed * 0.8'}
            onCommit={(next) => {
              if (next.trim()) store.updateNodeArg(nodeId, name, { $expr: next.trim() });
              else store.setError('$expr 不能为空');
            }}
          />
        )}
      </div>
      {mode === 'pose' && poseChoices.length === 0 && <div className="arg-hint">没有位姿可引用；先在“位姿”页记录。</div>}
      {mode === 'param' && paramChoices.length === 0 && <div className="arg-hint">没有匹配类型的程序参数。</div>}
    </div>
  );
}

function NodeInspector() {
  const store = useStudioStore();
  const state = useStudio();
  const node = state.program.nodes.find((candidate) => candidate.id === state.selectedNodeId);
  const desc = node ? state.registry.find((action) => action.id === node.action) : undefined;
  const issues = state.validation.errors.filter((issue) => issue.nodeId === state.selectedNodeId);
  if (!node) return <Empty>在节点列表或流程图里选择一个节点。</Empty>;
  return (
    <div className="inspector-section">
      <div className="field-row">
        <label>节点 id</label>
        <DraftText
          value={node.id}
          mono
          onCommit={(next) => {
            const id = next.trim();
            if (!id) return store.setError('节点 id 不能为空');
            if (id !== node.id && state.program.nodes.some((n) => n.id === id)) {
              return store.setError(`节点 id 已存在：${id}`);
            }
            if (id !== node.id) store.updateNode(node.id, { id });
          }}
        />
      </div>
      <div className="field-row">
        <label>动作</label>
        <select
          className="input"
          value={node.action}
          onChange={(event) => store.updateNodeAction(node.id, event.target.value)}
        >
          {!desc && <option value={node.action}>{node.action}（未知动作）</option>}
          {state.registry.map((action) => (
            <option key={action.id} value={action.id}>
              {action.title} · {action.id}
            </option>
          ))}
        </select>
      </div>
      <div className="field-row inline">
        <label>入口</label>
        <button className="btn btn-small" onClick={() => store.setEntry(node.id)} disabled={state.program.entry === node.id}>
          {state.program.entry === node.id ? '当前入口 ✓' : '设为入口'}
        </button>
        <label>超时</label>
        <DraftNumber
          value={node.timeoutMs ?? null}
          placeholder="无"
          min={1}
          step={100}
          onCommit={(value) => store.updateNode(node.id, { timeoutMs: Math.max(1, Math.round(value)) })}
          onEmpty={() => store.updateNode(node.id, { timeoutMs: undefined })}
        />
        <span className="unit">ms</span>
      </div>
      {desc && (
        <div className="action-note">
          <div className="action-note-title">{desc.title}</div>
          <div className="muted">{desc.description}</div>
          <div className="muted">事件：{desc.events.join(' / ') || '—'}</div>
        </div>
      )}
      <div className="section-title">参数</div>
      {!desc && <Empty>动作不在当前 registry 中，无法生成参数表单。</Empty>}
      {desc?.params.length === 0 && <Empty>该动作没有参数。</Empty>}
      {desc?.params.map((spec) => <ArgEditor key={spec.name} nodeId={node.id} name={spec.name} spec={spec} />)}
      {issues.length > 0 && (
        <div className="issue-list inline">
          {issues.map((issue, index) => (
            <div className="issue error" key={index}>
              <span className="mono">{issue.path}</span>
              <span>{issue.message}</span>
            </div>
          ))}
        </div>
      )}
      <div className="inline-actions">
        <button
          className="btn btn-ghost btn-small danger"
          onClick={() => {
            if (window.confirm(`删除节点 ${node.id}？`)) store.deleteNode(node.id);
          }}
        >
          删除节点
        </button>
      </div>
    </div>
  );
}

// -------------------------------------------------------------- program params

const BLANK_PARAM: ParamSpec = {
  name: 'speed',
  type: 'number',
  default: 0.5,
  min: 0,
  max: 1,
  step: 0.05,
  unit: '',
  options: null,
  apply: 'nextNode',
  description: '',
  ref: 'none',
};

function ParamForm({
  initial,
  oldName,
  onCancel,
}: {
  initial: ParamSpec;
  oldName: string | null;
  onCancel: () => void;
}) {
  const store = useStudioStore();
  const [form, setForm] = useState<ParamSpec>({ ...initial });
  const [optionsText, setOptionsText] = useState((initial.options ?? []).join(', '));
  const patch = (value: Partial<ParamSpec>) => setForm((prev) => ({ ...prev, ...value }));

  const changeType = (type: ParamType) => {
    const fallback: ParamValue =
      type === 'boolean' ? false : type === 'string' || type === 'enum' ? '' : 0;
    patch({
      type,
      default: fallback,
      options: type === 'enum' ? optionsText.split(',').map((v) => v.trim()).filter(Boolean) : null,
      min: type === 'number' || type === 'integer' ? form.min ?? null : null,
      max: type === 'number' || type === 'integer' ? form.max ?? null : null,
      step: type === 'number' || type === 'integer' ? form.step ?? null : null,
      unit: type === 'number' || type === 'integer' ? form.unit ?? '' : '',
      ref: type === 'string' ? form.ref ?? 'none' : 'none',
    });
  };

  const changeRef = (ref: RefKind) => {
    if (ref !== 'none' && form.type !== 'string') {
      patch({ ref, type: 'string', default: '', options: null, min: null, max: null, step: null });
      return;
    }
    patch({ ref });
  };

  const submit = () => {
    const options = form.type === 'enum'
      ? optionsText.split(',').map((v) => v.trim()).filter(Boolean)
      : null;
    const raw: Record<string, unknown> = {
      name: form.name.trim(),
      type: form.type,
      default: form.default,
      apply: form.apply,
      min: form.min,
      max: form.max,
      step: form.step,
      unit: form.unit,
      options,
      description: form.description,
      ...(form.ref && form.ref !== 'none' ? { ref: form.ref } : {}),
    };
    const parsed = parseParamSpec(raw, true);
    if (!parsed.ok || !parsed.spec) {
      store.setError(`参数定义无效：${parsed.ok ? '未知错误' : parsed.error}`);
      return;
    }
    if ((parsed.spec.ref === 'path' || parsed.spec.ref === 'pose') && parsed.spec.type !== 'string') {
      store.setError(`参数 ${parsed.spec.name}：ref '${parsed.spec.ref}' 要求 type 'string'`);
      return;
    }
    if (parsed.spec.name !== form.name.trim()) {
      store.setError('参数名不能为空');
      return;
    }
    const spec = paramSpecToJson(parsed.spec) as ParamSpec;
    if (oldName === null) {
      if (store.addParam(spec)) {
        store.setNoticeText('success', `已添加参数 ${spec.name}`);
        onCancel();
      }
    } else {
      store.updateParam(oldName, spec);
      store.setNoticeText('success', `已更新参数 ${spec.name}`);
      onCancel();
    }
  };

  return (
    <div className="param-form">
      <div className="form-grid">
        <label className="field-row">
          <span>名称</span>
          <DraftText value={form.name} mono onCommit={(name) => patch({ name })} disabled={oldName !== null} />
        </label>
        <label className="field-row">
          <span>类型</span>
          <select className="input" value={form.type} onChange={(event) => changeType(event.target.value as ParamType)}>
            {PARAM_TYPES.map((type) => (
              <option key={type} value={type}>
                {type}
              </option>
            ))}
          </select>
        </label>
        <label className="field-row">
          <span>apply</span>
          <select
            className="input"
            value={form.apply}
            onChange={(event) => patch({ apply: event.target.value as ParamSpec['apply'] })}
          >
            {APPLY_MODES.map((apply) => (
              <option key={apply} value={apply}>
                {apply} · {applyLabel(apply)}
              </option>
            ))}
          </select>
        </label>
        <label className="field-row">
          <span>ref</span>
          <select className="input" value={form.ref ?? 'none'} onChange={(event) => changeRef(event.target.value as RefKind)}>
            {REF_KINDS.map((ref) => (
              <option key={ref} value={ref}>
                {ref}
              </option>
            ))}
          </select>
        </label>
        <label className="field-row">
          <span>默认值</span>
          <ParamControl
            key={form.type}
            spec={{ ...form, options: form.type === 'enum' ? optionsText.split(',').map((v) => v.trim()).filter(Boolean) : form.options }}
            value={form.default}
            onChange={(value) => patch({ default: value })}
            onInvalid={(message) => store.setError(`默认值：${message}`)}
          />
        </label>
        {(form.type === 'number' || form.type === 'integer') && (
          <>
            <label className="field-row">
              <span>min</span>
              <DraftNumber value={form.min ?? null} onCommit={(value) => patch({ min: value })} onEmpty={() => patch({ min: null })} />
            </label>
            <label className="field-row">
              <span>max</span>
              <DraftNumber value={form.max ?? null} onCommit={(value) => patch({ max: value })} onEmpty={() => patch({ max: null })} />
            </label>
            <label className="field-row">
              <span>step</span>
              <DraftNumber value={form.step ?? null} onCommit={(value) => patch({ step: value })} onEmpty={() => patch({ step: null })} />
            </label>
            <label className="field-row">
              <span>单位</span>
              <DraftText value={form.unit ?? ''} placeholder="如 m/s" onCommit={(unit) => patch({ unit })} />
            </label>
          </>
        )}
        {form.type === 'enum' && (
          <label className="field-row wide">
            <span>options（逗号分隔）</span>
            <DraftText
              value={optionsText}
              placeholder="red, blue, green"
              onCommit={(text) => {
                setOptionsText(text);
                patch({ options: text.split(',').map((v) => v.trim()).filter(Boolean) });
              }}
            />
          </label>
        )}
        <label className="field-row wide">
          <span>描述</span>
          <DraftText value={form.description ?? ''} onCommit={(description) => patch({ description })} />
        </label>
      </div>
      <div className="inline-actions">
        <button className="btn btn-accent btn-small" onClick={submit}>
          {oldName === null ? '添加参数' : '保存参数'}
        </button>
        <button className="btn btn-ghost btn-small" onClick={onCancel}>
          取消
        </button>
      </div>
    </div>
  );
}

function ParamStatusBadge({ state }: { state: string }) {
  if (state === 'applied') return <Badge tone="ok">applied · 已生效</Badge>;
  if (state === 'pending') return <Badge tone="warn">pending · 下一节点</Badge>;
  if (state === 'needsRestart') return <Badge tone="danger">needsRestart · 需重启</Badge>;
  return <Badge tone="muted">{state}</Badge>;
}

function RuntimeParamsSection() {
  const store = useStudioStore();
  const state = useStudio();
  const items = state.paramState?.params ?? [];
  const [drafts, setDrafts] = useState<Record<string, ParamValue>>({});
  const running = state.runner?.state === 'RUNNING';
  const canHot = state.status === 'online' && running && state.hostActive;

  useEffect(() => {
    // Drop stale drafts when a new run or a param state refresh replaces values.
    setDrafts({});
  }, [state.lastRunAt]);

  if (items.length === 0) {
    return (
      <div className="runtime-params">
        <div className="section-title">运行中参数</div>
        <Empty>
          {state.hostActive
            ? '还没有 params.state。运行程序后会显示每个参数的运行值与应用状态。'
            : 'AutoHost OpMode 未运行，无法获取运行参数。'}
        </Empty>
      </div>
    );
  }

  return (
    <div className="runtime-params">
      <div className="section-title">
        运行中参数 <span className="muted">（按 apply 时机发送 params.set）</span>
      </div>
      {!running && <div className="note warn">程序未处于 RUNNING；仍可查看状态，热调按钮已禁用。</div>}
      {items.map((item) => {
        const spec = state.program.params.find((param) => param.name === item.name);
        const draft = drafts[item.name] ?? (item.value as ParamValue);
        return (
          <div className="hot-param" key={item.name}>
            <div className="hot-param-head">
              <span className="mono">{item.name}</span>
              <Badge tone="muted">{typeLabel(spec?.type ?? item.type)}</Badge>
              <Badge tone="neutral">{applyLabel(spec?.apply ?? item.apply)}</Badge>
              <ParamStatusBadge state={item.state} />
            </div>
            <div className="hot-param-meta">
              <span>
                运行值：<b>{String(item.value)}</b>
              </span>
              {item.pending !== undefined && (
                <span>
                  待生效：<b>{String(item.pending)}</b>
                </span>
              )}
              {item.apply === 'live' && <span>live 修改立即生效</span>}
              {item.apply === 'nextNode' && <span>下一节点启动时生效</span>}
              {item.apply === 'restart' && <span>需重启运行生效</span>}
            </div>
            <div className="hot-param-edit">
              {spec ? (
                <ParamControl
                  spec={spec}
                  value={draft}
                  disabled={!canHot}
                  onChange={(value) => setDrafts((prev) => ({ ...prev, [item.name]: value }))}
                  onInvalid={(message) => store.setError(`运行参数 ${item.name}：${message}，旧值保留`)}
                />
              ) : (
                <span className="muted">程序已没有该参数，无法热调。</span>
              )}
              <button
                className="btn btn-small"
                disabled={!canHot || !spec}
                onClick={async () => {
                  const ok = await store.setParamHot(item.name, draft);
                  if (ok) setDrafts((prev) => {
                    const next = { ...prev };
                    delete next[item.name];
                    return next;
                  });
                }}
              >
                发送 params.set
              </button>
            </div>
          </div>
        );
      })}
      <div className="inline-actions">
        <button className="btn btn-ghost btn-small" onClick={() => void store.refreshParams()} disabled={state.status !== 'online'}>
          刷新 params.state
        </button>
        {state.paramState?.restartRequired && <Badge tone="danger">有参数需要重启运行生效</Badge>}
      </div>
    </div>
  );
}

function ParamsInspector() {
  const store = useStudioStore();
  const state = useStudio();
  const [editing, setEditing] = useState<{ initial: ParamSpec; oldName: string | null } | null>(null);
  const params = state.program.params;

  return (
    <div className="inspector-section">
      <div className="section-head">
        <div className="section-title">程序参数（{params.length}）</div>
        <button
          className="btn btn-small"
          onClick={() => setEditing({ initial: { ...BLANK_PARAM }, oldName: null })}
          disabled={editing !== null}
        >
          ＋ 添加参数
        </button>
      </div>
      {editing && (
        <ParamForm
          initial={editing.initial}
          oldName={editing.oldName}
          onCancel={() => setEditing(null)}
        />
      )}
      {params.length === 0 && <Empty>还没有程序参数。节点参数可用 $param 引用这里声明的参数。</Empty>}
      {params.map((param) => {
        const runtime = state.paramState?.params?.find((item) => item.name === param.name);
        return (
          <div className="param-row" key={param.name}>
            <div className="param-row-head">
              <span className="mono">{param.name}</span>
              <Badge tone="muted">{typeLabel(param.type)}</Badge>
              <Badge tone={param.apply === 'live' ? 'ok' : param.apply === 'nextNode' ? 'warn' : 'danger'}>
                {paramBadgeText(param.apply)}
              </Badge>
              {runtime && <ParamStatusBadge state={runtime.state} />}
            </div>
            <div className="param-row-meta">
              <span>默认 {describeDefault(param.default)}</span>
              {describeParamRange(param) && <span>范围 {describeParamRange(param)}</span>}
              {param.description && <span>{param.description}</span>}
            </div>
            <div className="param-row-edit">
              <span className="muted">当前值</span>
              <ParamControl
                spec={param}
                value={state.program.paramValues[param.name] ?? param.default}
                onChange={(value) => store.setParamValue(param.name, value)}
                onInvalid={(message) => store.setError(`参数 ${param.name}：${message}，已保留原值`)}
              />
              <button className="btn btn-ghost btn-small" onClick={() => setEditing({ initial: { ...param }, oldName: param.name })}>
                编辑
              </button>
              <button
                className="btn btn-ghost btn-small danger"
                onClick={() => {
                  if (window.confirm(`删除参数 ${param.name}？引用它的节点将校验失败。`)) store.removeParam(param.name);
                }}
              >
                删除
              </button>
            </div>
          </div>
        );
      })}
      <RuntimeParamsSection />
    </div>
  );
}

// ---------------------------------------------------------------------- poses

function PosesInspector() {
  const store = useStudioStore();
  const state = useStudio();
  const [name, setName] = useState('');
  const [editingName, setEditingName] = useState<string | null>(null);
  const [rename, setRename] = useState('');
  const poses = Object.entries(state.program.poses);

  return (
    <div className="inspector-section">
      <div className="section-head">
        <div className="section-title">位姿（{poses.length}）</div>
        <span className="muted">heading 单位：度</span>
      </div>
      <div className="record-row">
        <input
          className="input"
          placeholder="新位姿名称，如 startLeft"
          value={name}
          onChange={(event) => setName(event.target.value)}
        />
        <button
          className="btn btn-accent btn-small"
          disabled={!state.pick || !name.trim()}
          title={state.pick ? '把 pick 实时位姿保存为命名位姿' : '没有可用选点位姿'}
          onClick={() => {
            if (store.recordPoseFromPick(name)) setName('');
          }}
        >
          记录当前选点
        </button>
      </div>
      {!state.pick && <div className="note warn">没有可用选点位姿：连接机器人、启动 Auto Studio Pick Pose 并用 A 确认。</div>}
      {poses.length === 0 && <Empty>还没有命名位姿。</Empty>}
      {poses.map(([poseName, pose]) => (
        <div className="pose-row" key={poseName}>
          <div className="pose-head">
            {editingName === poseName ? (
              <>
                <input className="input" value={rename} onChange={(event) => setRename(event.target.value)} />
                <button
                  className="btn btn-small"
                  onClick={() => {
                    if (store.renamePose(poseName, rename)) setEditingName(null);
                  }}
                >
                  保存名
                </button>
                <button className="btn btn-ghost btn-small" onClick={() => setEditingName(null)}>
                  取消
                </button>
              </>
            ) : (
              <>
                <span className="mono">{poseName}</span>
                <button
                  className="btn btn-ghost btn-small"
                  onClick={() => {
                    store.selectNode(null);
                    setEditingName(poseName);
                    setRename(poseName);
                  }}
                >
                  重命名
                </button>
                <button
                  className="btn btn-ghost btn-small danger"
                  onClick={() => {
                    if (window.confirm(`删除位姿 ${poseName}？引用它的节点将校验失败。`)) store.deletePose(poseName);
                  }}
                >
                  删除
                </button>
              </>
            )}
          </div>
          <div className="pose-grid">
            <label>
              <span>x</span>
              <DraftNumber value={pose.x} onCommit={(value) => store.updatePose(poseName, { ...pose, x: value })} />
            </label>
            <label>
              <span>y</span>
              <DraftNumber value={pose.y} onCommit={(value) => store.updatePose(poseName, { ...pose, y: value })} />
            </label>
            <label>
              <span>heading°</span>
              <DraftNumber
                value={pose.headingDeg}
                onCommit={(value) => store.updatePose(poseName, { ...pose, headingDeg: value })}
              />
            </label>
          </div>
        </div>
      ))}
    </div>
  );
}

// ---------------------------------------------------------------------- paths

function PathsInspector() {
  const store = useStudioStore();
  const state = useStudio();
  const selectedId = state.selectedPathId;
  const doc = selectedId ? state.program.paths[selectedId] : undefined;
  const start = doc?.startPoint;
  const fileRef = useMemo(() => ({ current: null as HTMLInputElement | null }), []);

  const description = (() => {
    if (!doc) return null;
    const segmentCount = Array.isArray(doc.sequence)
      ? doc.sequence.filter((item) => item.kind === 'path').length
      : Array.isArray(doc.lines)
        ? doc.lines.length
        : 0;
    return { segmentCount };
  })();

  return (
    <div className="inspector-section">
      <div className="section-head">
        <div className="section-title">路径（{Object.keys(state.program.paths).length}）</div>
        <div className="row">
          <input
            ref={(node) => {
              fileRef.current = node;
            }}
            type="file"
            accept=".json,application/json"
            style={{ display: 'none' }}
            onChange={async (event) => {
              const file = event.target.files?.[0];
              if (!file) return;
              const text = await readFileText(file);
              store.importPathText(text, file.name, state.autoAddVisualizerNode);
              event.target.value = '';
            }}
          />
          <button className="btn btn-small" onClick={() => fileRef.current?.click()}>
            导入 .pp.json
          </button>
          <button className="btn btn-small" onClick={() => store.newPath()}>
            新建空路径
          </button>
        </div>
      </div>
      <div className="row">
        <select
          className="input"
          value={selectedId ?? ''}
          onChange={(event) => store.selectPath(event.target.value || null)}
        >
          <option value="">选择路径…</option>
          {Object.keys(state.program.paths).map((id) => (
            <option key={id} value={id}>
              {id}
            </option>
          ))}
        </select>
      </div>
      {!doc && <Empty>导入或新建一条 .pp.json（v3/v4）路径。路径编辑在可视化器中进行。</Empty>}
      {doc && (
        <>
          <div className="path-meta">
            <Badge tone="muted">version {String(doc.version ?? '?')}</Badge>
            <Badge tone="muted">{String(doc.coordinateSystem ?? 'coordinateSystem?')}</Badge>
            <Badge tone="accent">{description?.segmentCount ?? 0} 段</Badge>
          </div>
          <div className="field-row-inline">
            <button className="btn btn-small" onClick={() => store.loadPathInVisualizer()} disabled={!state.visualizerReady}>
              发送到可视化器编辑
            </button>
            <button
              className="btn btn-small"
              onClick={() =>
                downloadText(`${safeFileName(selectedId ?? 'path')}.pp.json`, JSON.stringify(doc, null, 2))
              }
            >
              下载 .pp.json
            </button>
            <button
              className="btn btn-small btn-ghost"
              onClick={async () => {
                const ok = await copyText(JSON.stringify(doc, null, 2));
                store.setNoticeText(ok ? 'success' : 'warning', ok ? '已复制路径 JSON' : '复制失败');
              }}
            >
              复制 JSON
            </button>
          </div>
          <div className="section-title">startPoint（嵌入路径起点）</div>
          {!start && <div className="note warn">该路径没有 startPoint。</div>}
          {start && (
            <>
              <div className="pose-grid">
                <label>
                  <span>x</span>
                  <DraftNumber
                    value={start.x}
                    onCommit={(value) =>
                      store.applyPoseToPathStart(selectedId!, {
                        x: value,
                        y: start.y,
                        headingDeg: start.headingDeg ?? 0,
                      })
                    }
                  />
                </label>
                <label>
                  <span>y</span>
                  <DraftNumber
                    value={start.y}
                    onCommit={(value) =>
                      store.applyPoseToPathStart(selectedId!, {
                        x: start.x,
                        y: value,
                        headingDeg: start.headingDeg ?? 0,
                      })
                    }
                  />
                </label>
                <label>
                  <span>heading°</span>
                  <DraftNumber
                    value={start.headingDeg ?? 0}
                    onCommit={(value) =>
                      store.applyPoseToPathStart(selectedId!, { x: start.x, y: start.y, headingDeg: value })
                    }
                  />
                </label>
              </div>
              <div className="inline-actions">
                <button
                  className="btn btn-small"
                  disabled={!state.pick}
                  title="把当前选点位姿写入 startPoint"
                  onClick={() => store.applyPickToPathStart(selectedId!)}
                >
                  用当前选点替换 startPoint
                </button>
                {state.pick && (
                  <Badge tone="accent">
                    pick ({state.pick.x.toFixed(2)}, {state.pick.y.toFixed(2)}, {state.pick.headingDeg.toFixed(1)}°)
                  </Badge>
                )}
              </div>
            </>
          )}
          <div className="note">
            路径文档按 v3/v4 原样保存；分段/路线在可视化器里编辑。路径泳道中的 startMs/endMs 修改的是
            <code>motion.followPath</code> 节点，不会改动路径 JSON。
          </div>
          <div className="inline-actions">
            <button
              className="btn btn-ghost btn-small danger"
              onClick={() => {
                if (window.confirm(`删除路径 ${selectedId}？`)) store.deletePath(selectedId!);
              }}
            >
              删除路径
            </button>
          </div>
        </>
      )}
    </div>
  );
}

// ----------------------------------------------------------------- validation

function ValidationInspector() {
  const store = useStudioStore();
  const state = useStudio();
  const { errors, warnings } = state.validation;
  const locate = (issue: (typeof errors)[number]) => {
    if (issue.nodeId) store.selectNode(issue.nodeId);
    if (issue.pathId) store.selectPath(issue.pathId);
    locateInEditor(issue.nodeId, issue.pathId);
  };
  return (
    <div className="inspector-section">
      <div className="section-head">
        <div className="section-title">校验结果</div>
        <Badge tone={errors.length === 0 ? 'ok' : 'danger'}>
          {errors.length === 0 ? '通过' : `${errors.length} 个错误`}
        </Badge>
      </div>
      {warnings.length > 0 && (
        <>
          <div className="section-title">警告（{warnings.length}）</div>
          <div className="issue-list">
            {warnings.map((issue, index) => (
              <button className="issue warning" key={index} onClick={() => locate(issue)} title="定位">
                <span className="mono">{issue.path}</span>
                <span>{issue.message}</span>
              </button>
            ))}
          </div>
        </>
      )}
      {errors.length === 0 && <div className="note ok">与后端 ProgramParser 规则一致：保存/运行前校验通过。</div>}
      {errors.length > 0 && (
        <div className="issue-list">
          {errors.map((issue, index) => (
            <button
              className="issue error"
              key={index}
              onClick={() => locate(issue)}
              title="点击定位到节点或路径"
            >
              <span className="mono">{issue.path}</span>
              <span>{issue.message}</span>
            </button>
          ))}
        </div>
      )}
      <div className="note muted">
        真机保存/运行/导出时后端仍会再次校验并可能返回 PROGRAM_INVALID；前端校验只是提前拦截。
      </div>
    </div>
  );
}

// ------------------------------------------------------------------------ run

function RunInspector() {
  const store = useStudioStore();
  const state = useStudio();
  const runner = state.runner;
  return (
    <div className="inspector-section">
      <div className="section-head">
        <div className="section-title">运行状态</div>
        <Badge tone={runner?.state === 'RUNNING' ? 'ok' : runner?.state === 'ERROR' ? 'danger' : 'muted'}>
          {runner?.state ?? '无状态'}
        </Badge>
      </div>
      {!state.hostActive && (
        <div className="note warn">
          机器人上没有 AutoHost OpMode（<code>Auto Studio</code>）运行。请先在 8000 控制面板初始化并启动它。
        </div>
      )}
      {!runner && <Empty>还没有 program.state。运行程序后显示。</Empty>}
      {runner && (
        <div className="kv-grid">
          <div className="kv">
            <span className="k">state</span>
            <span className="v mono">{String(runner.state ?? '—')}</span>
          </div>
          <div className="kv">
            <span className="k">node</span>
            <span className="v mono">{String(runner.node ?? '—')}</span>
          </div>
          <div className="kv">
            <span className="k">lastNode</span>
            <span className="v mono">{String(runner.lastNode ?? '—')}</span>
          </div>
          <div className="kv">
            <span className="k">lastOutcome</span>
            <span className="v">{String(runner.lastOutcome ?? '—')}</span>
          </div>
          {runner.error != null && (
            <div className="kv">
              <span className="k">error</span>
              <span className="v error-text">{String(runner.error)}</span>
            </div>
          )}
          {runner.programName != null && (
            <div className="kv">
              <span className="k">program</span>
              <span className="v mono">{String(runner.programName)}</span>
            </div>
          )}
        </div>
      )}
      <div className="inline-actions">
        <button
          className="btn btn-accent btn-small"
          disabled={state.status !== 'online' || !state.hostActive || !!state.busy}
          onClick={() => void store.runProgram()}
        >
          ▶ 运行当前程序
        </button>
        <button
          className="btn btn-small"
          disabled={state.status !== 'online' || !!state.busy}
          onClick={() => void store.stopProgram()}
        >
          ■ 停止
        </button>
        <button className="btn btn-ghost btn-small" disabled={state.status !== 'online'} onClick={() => void store.refreshState()}>
          刷新状态
        </button>
      </div>
      <div className="section-title">遥测（program.telemetry / telemetry）</div>
      {state.telemetry ? (
        <JsonBlock value={state.telemetry} maxHeight={300} />
      ) : (
        <Empty>还没有遥测帧。</Empty>
      )}
    </div>
  );
}

// ----------------------------------------------------------------------- pick

function PickInspector() {
  const store = useStudioStore();
  const state = useStudio();
  const [poseName, setPoseName] = useState('picked');
  const [targetPath, setTargetPath] = useState(state.selectedPathId ?? '');
  const pick = state.pick;
  const meta = state.pickMeta;
  const targets = Object.keys(state.program.paths);
  const canRecordRemote = state.status === 'online' && (state.hostActive || meta.active);

  return (
    <div className="inspector-section">
      <div className="section-head">
        <div className="section-title">手柄选点</div>
        <Badge tone={meta.link ? 'ok' : 'warn'}>{meta.link ? '链路活跃' : '链路未确认'}</Badge>
      </div>
      <div className="pill-row">
        <Badge tone="muted">hostActive {String(state.hostActive)}</Badge>
        <Badge tone={meta.active ? 'ok' : 'muted'}>pickActive {String(meta.active)}</Badge>
        <Badge tone={meta.valid ? 'ok' : 'muted'}>valid {String(meta.valid)}</Badge>
        <Badge tone={meta.confirmed ? 'accent' : 'muted'}>confirmed {String(meta.confirmed)}</Badge>
      </div>
      {pick ? (
        <div className="pose-grid">
          <label>
            <span>x</span>
            <span className="mono value">{pick.x.toFixed(3)}</span>
          </label>
          <label>
            <span>y</span>
            <span className="mono value">{pick.y.toFixed(3)}</span>
          </label>
          <label>
            <span>heading°</span>
            <span className="mono value">{pick.headingDeg.toFixed(2)}</span>
          </label>
        </div>
      ) : (
        <Empty>
          没有可用选点位姿。启动 <code>Auto Studio Pick Pose</code>，保持本页面在线；左摇杆移动、右摇杆转向、A
          冻结确认、B 取消。机器人每 1 s 自动心跳。
        </Empty>
      )}
      <div className="record-row">
        <input className="input" value={poseName} onChange={(event) => setPoseName(event.target.value)} placeholder="位姿名称" />
        <button
          className="btn btn-accent btn-small"
          disabled={!pick || !poseName.trim()}
          onClick={() => {
            if (store.recordPoseFromPick(poseName)) store.setNoticeText('success', `已记录为位姿 ${poseName.trim()}`);
          }}
        >
          记录为位姿
        </button>
      </div>
      <div className="record-row">
        <select
          className="input"
          value={targets.includes(targetPath) ? targetPath : ''}
          onChange={(event) => setTargetPath(event.target.value)}
        >
          <option value="">选择要改 startPoint 的路径…</option>
          {targets.map((id) => (
            <option key={id} value={id}>
              {id}
            </option>
          ))}
        </select>
        <button
          className="btn btn-small"
          disabled={!pick || !targetPath || !targets.includes(targetPath)}
          onClick={() => store.applyPickToPathStart(targetPath)}
        >
          替换路径 startPoint
        </button>
      </div>
      <div className="inline-actions">
        <button
          className="btn btn-small"
          disabled={!canRecordRemote}
          title={
            meta.active
              ? 'PickPose 运行中：冻结确认并广播 confirmed=true'
              : 'AutoHost 运行中：记录底盘当前位姿'
          }
          onClick={() => void store.recordPick()}
        >
          {meta.active ? 'pick.record 冻结确认' : 'pick.record 记录机器人位姿'}
        </button>
        <button className="btn btn-ghost btn-small" disabled={state.status !== 'online'} onClick={() => void store.fetchPickState()}>
          刷新 pick.state
        </button>
      </div>
      <div className="note">
        <code>pick.record</code> 成功后返回 <code>pick.recorded</code> 并更新 pick；若 PickPose 正在运行，会同时把 confirmation
        置为 true。无可用位姿时后端返回 <code>POSE_UNAVAILABLE</code>。
      </div>
    </div>
  );
}

// -------------------------------------------------------------------- wrapper

export function Inspector() {
  const state = useStudio();
  const [tab, setTab] = useState<TabKey>('node');
  const errorCount = state.validation.errors.length;
  const warningCount = state.validation.warnings.length;

  useEffect(() => {
    const show = (event: Event) => {
      const detail = (event as CustomEvent<{ nodeId?: string; pathId?: string }>).detail;
      if (detail?.nodeId) setTab('node');
      else if (detail?.pathId) setTab('paths');
    };
    window.addEventListener('auto-studio:show-program', show);
    return () => window.removeEventListener('auto-studio:show-program', show);
  }, []);

  return (
    <Panel className="inspector" title="Inspector" subtitle="选中节点 / 参数 / 位姿 / 路径 / 校验 / 运行 / 选点">
      <div className="inspector-tabs">
        {TABS.map(([key, label]) => (
          <button key={key} className={`tab ${tab === key ? 'active' : ''}`} onClick={() => setTab(key)}>
            {label}
            {key === 'validate' && errorCount > 0 && <span className="tab-count error">{errorCount}</span>}
            {key === 'validate' && errorCount === 0 && warningCount > 0 && (
              <span className="tab-count warn">{warningCount}</span>
            )}
            {key === 'node' && state.selectedNodeId && <span className="tab-dot" />}
          </button>
        ))}
      </div>
      <div className="inspector-body">
        {tab === 'node' && <NodeInspector />}
        {tab === 'params' && <ParamsInspector />}
        {tab === 'poses' && <PosesInspector />}
        {tab === 'paths' && <PathsInspector />}
        {tab === 'validate' && <ValidationInspector />}
        {tab === 'run' && <RunInspector />}
        {tab === 'pick' && <PickInspector />}
      </div>
    </Panel>
  );
}
