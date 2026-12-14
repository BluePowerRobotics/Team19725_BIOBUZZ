/**
 * 参数检查器（右侧栏 320px）。
 *
 * 三种形态：
 * 1. 选中节点 → 节点面板（action 更换 / 时间 / 动态参数 / 时序 / 出边 / 校验消息）
 * 2. 选中边   → `EdgeInspector`（kind / ms / guard）
 * 3. 无选中   → 程序级设置（程序名 / 队伍颜色 / globals 三项）
 *
 * 参数区**完全由 `ActionSpec.params` 驱动**，换 action 时用
 * `shared/program.remapParams` 保留能匹配的参数（同名且能过新 spec 校验）。
 */

import { useMemo, useState, type ReactElement } from 'react';
import {
  AUTONOMOUS_DURATION_MS,
  DUR_KIND_LABEL,
  EDGE_KIND_LABEL,
  LANES,
  isOverBudget,
  robotLaneNominalMs,
} from '../../model/ir';
import type { ProgramNode } from '../../model/ir';
import { findSpec, groupByCategory, type ActionSpec, type ParamSpec } from '../../model/spec';
import { useEditor } from '../../store/editor';
import { fmtMs } from '../shared/format';
import { remapParams } from '../shared/program';
import ParamEditor from './ParamEditor';
import EdgeInspector from './EdgeInspector';
import './Inspector.css';

/** 参数分组标题（`spec.group` → 中文），按此顺序渲染 */
const GROUP_ORDER: { id: NonNullable<ParamSpec['group']>; title: string }[] = [
  { id: 'main', title: '主要参数' },
  { id: 'timing', title: '时序' },
  { id: 'motion', title: '运动' },
  { id: 'path', title: '路径' },
  { id: 'safety', title: '安全' },
  { id: 'advanced', title: '高级' },
];

export interface InspectorProps {
  /** 额外的 CSS 类名 */
  className?: string;
}

export default function Inspector({ className }: InspectorProps): ReactElement {
  const { selectedNode, selectedEdge, state } = useEditor();
  const selectedZoneId = state.selectedZoneId;

  const rootClass = `inspector${className === undefined ? '' : ` ${className}`}`;

  if (selectedEdge !== undefined) {
    return (
      <div className={rootClass}>
        <EdgeInspector />
      </div>
    );
  }

  if (selectedNode !== undefined) {
    return (
      <div className={rootClass}>
        <NodeInspector node={selectedNode} />
      </div>
    );
  }

  return (
    <div className={rootClass}>
      <ProgramSettings selectedZoneId={selectedZoneId} />
    </div>
  );
}

// ============================================================ 节点面板

function NodeInspector({ node }: { node: ProgramNode }): ReactElement {
  const { registry, issues, updateNode, deleteNode, addEdge, deleteEdge, selectEdge, program } = useEditor();
  const spec = findSpec(registry, node.action);
  const [changing, setChanging] = useState(false);

  /** 该节点的校验问题 */
  const nodeIssues = useMemo(() => issues.filter((i) => i.nodeId === node.id), [issues, node.id]);

  /** 参数按 group 分组 */
  const groups = useMemo(() => {
    const buckets = new Map<string, ParamSpec[]>();
    for (const id of GROUP_ORDER) buckets.set(id.id, []);
    for (const p of spec?.params ?? []) {
      if (p.hidden === true) continue;
      const key = p.group ?? 'main';
      const arr = buckets.get(key) ?? [];
      arr.push(p);
      buckets.set(key, arr);
    }
    return GROUP_ORDER.map((g) => ({ ...g, params: buckets.get(g.id) ?? [] })).filter((g) => g.params.length > 0);
  }, [spec]);

  /** 时序参数（leadMs / settleMs）单独提醒「会计入时间轴占位」 */
  const timingParams = useMemo(
    () => (spec?.params ?? []).filter((p) => p.key === 'leadMs' || p.key === 'settleMs'),
    [spec],
  );

  /** 该动作注册的时长模型 */
  const durModel = spec?.duration;

  const setParam = (key: string, value: unknown, coalesceKey?: string): void => {
    updateNode(
      node.id,
      { params: { ...node.params, [key]: value as ProgramNode['params'][string] } },
      coalesceKey,
    );
  };

  const otherNodes = program.nodes.filter((n) => n.id !== node.id);

  return (
    <div className="insp-sections">
      {/* ---------------------------------------- 基本 */}
      <section className="insp-section">
        <div className="insp-head">
          <span className="insp-id mono">{node.id}</span>
          <span className={`badge badge--lane-${node.lane}`}>{laneName(node.lane)}</span>
          <button
            type="button"
            className="btn btn--sm btn--danger insp-head-right"
            title="删除节点 (Delete)"
            onClick={() => {
              deleteNode(node.id);
            }}
          >
            删除
          </button>
        </div>

        <div className="insp-row">
          <span className="insp-key">动作</span>
          <span className="insp-val">
            {spec?.name ?? node.action}
            <span className="faint mono insp-sub">{node.action}</span>
          </span>
          <button type="button" className="btn btn--sm btn--ghost" onClick={() => setChanging((v) => !v)}>
            更换
          </button>
        </div>

        {changing ? (
          <ActionPicker
            current={node.action}
            onPick={(actionId: string) => {
              const next = findSpec(registry, actionId);
              if (next === undefined) return;
              updateNode(node.id, {
                action: actionId,
                params: remapParams(node.params, next),
                t: { ...node.t, durKind: next.duration.kind },
              });
              setChanging(false);
            }}
            onCancel={() => {
              setChanging(false);
            }}
          />
        ) : null}

        {spec?.doc !== undefined ? <div className="insp-doc">{spec.doc}</div> : null}
      </section>

      {/* ---------------------------------------- 时间 */}
      <section className="insp-section">
        <div className="insp-section-title">时间</div>
        <TimeRow
          label="起点"
          value={node.t.start}
          max={AUTONOMOUS_DURATION_MS}
          onChange={(start) => {
            updateNode(node.id, { t: { ...node.t, start } }, `start:${node.id}`);
          }}
        />
        <TimeRow
          label="时长"
          value={node.t.dur}
          min={0}
          max={AUTONOMOUS_DURATION_MS}
          onChange={(dur) => {
            updateNode(node.id, { t: { ...node.t, dur } }, `dur:${node.id}`);
          }}
        />
        <div className="insp-row">
          <span className="insp-key">时长类型</span>
          <span className="insp-val">
            <span className={`insp-durkind insp-durkind--${node.t.durKind}`}>{DUR_KIND_LABEL[node.t.durKind]}</span>
            <span className="faint insp-sub">来自 spec，不可改</span>
          </span>
        </div>
        <div className="insp-row">
          <span className="insp-key">结束</span>
          <span className="insp-val mono">{fmtMs(node.t.start + node.t.dur)}</span>
        </div>
        {durModel !== undefined ? (
          <div className="insp-meta faint">
            预算 {fmtMs(durModel.estimateMs)}
            {durModel.timeoutMs !== undefined ? ` · 超时 ${fmtMs(durModel.timeoutMs)}` : ''}
          </div>
        ) : null}
      </section>

      {/* ---------------------------------------- 时序（前摇/后摇） */}
      {timingParams.length > 0 ? (
        <section className="insp-section insp-section--timing">
          <div className="insp-section-title">时序</div>
          <div className="insp-timing-note">
            前摇 / 后摇已包含在动作时长里，并计入时间轴占位 —— 调大它们会让块变宽。
          </div>
          {timingParams.map((p) => (
            <ParamEditor
              key={p.key}
              spec={p}
              value={node.params[p.key] ?? p.default}
              onChange={(v, key) => {
                setParam(p.key, v, key);
              }}
            />
          ))}
        </section>
      ) : null}

      {/* ---------------------------------------- 动态参数 */}
      {groups.length === 0 ? (
        <section className="insp-section">
          <div className="insp-section-title">参数</div>
          <div className="insp-empty">该动作没有参数</div>
        </section>
      ) : (
        groups.map((g) => (
          <section key={g.id} className="insp-section">
            <div className="insp-section-title">{g.title}</div>
            {g.params
              .filter((p) => !(timingParams.length > 0 && g.id === 'timing' && (p.key === 'leadMs' || p.key === 'settleMs')))
              .map((p) => (
                <ParamEditor
                  key={p.key}
                  spec={p}
                  value={node.params[p.key] ?? p.default}
                  onChange={(v, key) => {
                    setParam(p.key, v, key);
                  }}
                  onPickPose={() => {
                    // 占位：场地视图实现后接过来（选择点位 → 回填 pose）
                  }}
                />
              ))}
          </section>
        ))
      )}

      {/* ---------------------------------------- 出边 */}
      <section className="insp-section">
        <div className="insp-section-title">出边（{node.out.length}）</div>
        {node.out.length === 0 ? (
          <div className="insp-empty">
            终止节点 —— 执行到这里就停下。
            {otherNodes.length > 0 ? ' 也可以从时间轴把右上角小圆点拖到另一个节点建立边。' : ''}
          </div>
        ) : (
          <ul className="insp-edges">
            {node.out.map((edge, i) => (
              <li key={`${edge.to}-${i}`} className={`insp-edge insp-edge--${edge.kind}`}>
                <button
                  type="button"
                  className="insp-edge-main"
                  title="选中这条边"
                  onClick={() => {
                    selectEdge({ from: node.id, index: i });
                  }}
                >
                  <span className={`insp-edge-kind insp-edge-kind--${edge.kind}`}>{EDGE_KIND_LABEL[edge.kind]}</span>
                  <span className="mono">→ {edge.to}</span>
                  {edge.kind === 'timeout' ? <span className="faint mono">{edge.ms ?? '?'}ms</span> : null}
                  {edge.kind === 'gate' ? (
                    <span className="faint mono insp-edge-guard">{edge.guard ?? '（空）'}</span>
                  ) : null}
                </button>
                <button
                  type="button"
                  className="insp-edge-del"
                  title="删除这条边"
                  onClick={() => {
                    deleteEdge(node.id, i);
                  }}
                >
                  ×
                </button>
              </li>
            ))}
          </ul>
        )}

        {otherNodes.length > 0 ? (
          <div className="insp-add-edge">
            <select
              className="insp-select"
              defaultValue=""
              onChange={(e) => {
                const to = e.target.value;
                if (to === '') return;
                addEdge(node.id, { to, kind: 'onDone' });
                e.target.value = '';
              }}
            >
              <option value="">新增完成边 →</option>
              {otherNodes.map((n) => (
                <option key={n.id} value={n.id}>
                  {n.id} · {n.action}
                </option>
              ))}
            </select>
          </div>
        ) : null}
      </section>

      {/* ---------------------------------------- 校验 */}
      {nodeIssues.length > 0 ? (
        <section className="insp-section insp-section--issues">
          <div className="insp-section-title">校验</div>
          <ul className="insp-issues">
            {nodeIssues.map((i, k) => (
              <li key={`${i.code}-${k}`} className={`insp-issue insp-issue--${i.level}`}>
                <span className="insp-issue-code mono">{i.code}</span>
                {i.message}
              </li>
            ))}
          </ul>
        </section>
      ) : null}
    </div>
  );
}

/** 带 range 的数值行（改 start / dur） */
function TimeRow({
  label,
  value,
  min = 0,
  max = AUTONOMOUS_DURATION_MS,
  onChange,
}: {
  label: string;
  value: number;
  min?: number;
  max?: number;
  onChange: (v: number) => void;
}): ReactElement {
  return (
    <div className="insp-row insp-row--time">
      <span className="insp-key">{label}</span>
      <input
        className="insp-input mono insp-time-input"
        type="number"
        min={min}
        max={max}
        step={100}
        value={Math.round(value)}
        onChange={(e) => {
          const n = Number(e.target.value);
          if (!Number.isFinite(n)) return;
          onChange(Math.min(max, Math.max(min, Math.round(n))));
        }}
      />
      <input
        className="insp-range insp-time-range"
        type="range"
        min={min}
        max={max}
        step={100}
        value={Math.round(value)}
        onChange={(e) => {
          onChange(Number(e.target.value));
        }}
      />
      <span className="insp-time-read faint mono">{fmtMs(value)}</span>
    </div>
  );
}

/** action 下拉（按分类分组） */
function ActionPicker({
  current,
  onPick,
  onCancel,
}: {
  current: string;
  onPick: (actionId: string) => void;
  onCancel: () => void;
}): ReactElement {
  const { registry } = useEditor();
  const groups = groupByCategory(registry);
  return (
    <div className="insp-picker">
      <select
        className="insp-select"
        value={current}
        onChange={(e) => {
          onPick(e.target.value);
        }}
      >
        {groups.map(({ category, actions }) => (
          <optgroup key={category.id} label={category.name}>
            {actions.map((a: ActionSpec) => (
              <option key={a.id} value={a.id}>
                {a.name} · {a.id}
              </option>
            ))}
          </optgroup>
        ))}
      </select>
      <button type="button" className="btn btn--sm btn--ghost" onClick={onCancel}>
        取消
      </button>
    </div>
  );
}

// ============================================================ 程序级设置

function ProgramSettings({ selectedZoneId }: { selectedZoneId: number | null }): ReactElement {
  const { program, setProgram, dispatch, addAllyZone, deleteAllyZone, selectZone } = useEditor();
  const usedMs = robotLaneNominalMs(program);
  const over = isOverBudget(program);

  /** globals 三项（CONTRACT 里声明的 OpMode 全局量） */
  const globals = program.globals;
  const startShots = typeof globals.START_SHOTS === 'number' ? globals.START_SHOTS : 4;
  const areaCycleMode = typeof globals.AREA_CYCLE_MODE === 'number' ? globals.AREA_CYCLE_MODE : 0;
  const secondCycleFirstArea = globals.SECOND_CYCLE_FIRST_AREA === true;

  const setGlobal = (key: string, value: number | boolean | string): void => {
    dispatch({ type: 'updateGlobals', patch: { [key]: value } });
  };

  const zone = program.allyZones.find((z) => z.id === selectedZoneId);

  return (
    <div className="insp-sections">
      <section className="insp-section">
        <div className="insp-section-title">程序</div>
        <div className="insp-row">
          <span className="insp-key">名称</span>
          <input
            className="insp-input"
            value={program.name}
            spellCheck={false}
            onChange={(e) => {
              setProgram({ ...program, name: e.target.value });
            }}
          />
        </div>

        <div className="insp-row">
          <span className="insp-key">队伍颜色</span>
          <div className="insp-segmented">
            {(['RED', 'BLUE'] as const).map((c) => (
              <button
                key={c}
                type="button"
                className={program.teamColor === c ? 'is-active' : ''}
                title={c === 'RED' ? '红队视角（不变）' : '蓝队视角：alliy 禁区自动镜像到场地另一侧'}
                onClick={() => {
                  if (program.teamColor === c) return;
                  setProgram(mirrorProgram(program, c));
                }}
              >
                {c}
              </button>
            ))}
          </div>
        </div>

        <div className="insp-meta faint">
          共 {program.nodes.length} 个节点 · {program.allyZones.length} 个队友区 · 名义 {fmtMs(usedMs)}
          {over ? ' · 已超预算' : ''}
        </div>
      </section>

      <section className="insp-section">
        <div className="insp-section-title">全局量（globals）</div>
        <div className="insp-row">
          <span className="insp-key">START_SHOTS</span>
          <input
            className="insp-input mono"
            type="number"
            min={0}
            max={10}
            value={startShots}
            onChange={(e) => {
              const n = Number(e.target.value);
              if (!Number.isFinite(n)) return;
              setGlobal('START_SHOTS', Math.round(n));
            }}
          />
        </div>
        <div className="insp-row">
          <span className="insp-key">AREA_CYCLE_MODE</span>
          <select
            className="insp-select"
            value={areaCycleMode}
            onChange={(e) => {
              setGlobal('AREA_CYCLE_MODE', Number(e.target.value));
            }}
          >
            <option value={0}>0 · 顺序轮转</option>
            <option value={1}>1 · 就近优先</option>
            <option value={2}>2 · 固定优先级</option>
          </select>
        </div>
        <div className="insp-row">
          <span className="insp-key">SECOND_CYCLE_FIRST_AREA</span>
          <label className="insp-switch">
            <input
              type="checkbox"
              checked={secondCycleFirstArea}
              onChange={(e) => {
                setGlobal('SECOND_CYCLE_FIRST_AREA', e.target.checked);
              }}
            />
            <span className="insp-switch-track" aria-hidden="true">
              <span className="insp-switch-knob" />
            </span>
            <span className="insp-switch-text">{secondCycleFirstArea ? '开' : '关'}</span>
          </label>
        </div>
      </section>

      {/* ---------------------------------------- 队友区 */}
      <section className="insp-section">
        <div className="insp-section-title">队友禁区（ally 泳道）</div>
        <ul className="insp-zones">
          {program.allyZones.map((z) => (
            <li
              key={z.id}
              className={`insp-zone${selectedZoneId === z.id ? ' is-selected' : ''}`}
              onClick={() => {
                selectZone(z.id);
              }}
            >
              <span className="insp-zone-dot" style={{ background: z.color }} />
              <span className="insp-zone-name">{z.name}</span>
              <span className="faint mono">
                {fmtMs(z.startMs)}–{fmtMs(z.endMs)}
              </span>
              <button
                type="button"
                className="insp-edge-del"
                title="删除该队友区"
                onClick={(e) => {
                  e.stopPropagation();
                  deleteAllyZone(z.id);
                }}
              >
                ×
              </button>
            </li>
          ))}
        </ul>
        <button
          type="button"
          className="btn btn--sm btn--ghost"
          onClick={() => {
            addAllyZone();
          }}
        >
          + 新增队友区
        </button>

        {zone !== undefined ? (
          <div className="insp-zone-edit">
            <div className="insp-row">
              <span className="insp-key">startMs</span>
              <input
                className="insp-input mono"
                type="number"
                min={0}
                max={AUTONOMOUS_DURATION_MS}
                step={100}
                value={zone.startMs}
                onChange={(e) => {
                  const n = Math.round(Number(e.target.value));
                  if (!Number.isFinite(n)) return;
                  dispatch({
                    type: 'updateAllyZone',
                    zone: { ...zone, startMs: Math.min(n, zone.endMs - 100) },
                  });
                }}
              />
            </div>
            <div className="insp-row">
              <span className="insp-key">endMs</span>
              <input
                className="insp-input mono"
                type="number"
                min={0}
                max={AUTONOMOUS_DURATION_MS}
                step={100}
                value={zone.endMs}
                onChange={(e) => {
                  const n = Math.round(Number(e.target.value));
                  if (!Number.isFinite(n)) return;
                  dispatch({
                    type: 'updateAllyZone',
                    zone: { ...zone, endMs: Math.max(n, zone.startMs + 100) },
                  });
                }}
              />
            </div>
          </div>
        ) : null}
      </section>
    </div>
  );
}

// ============================================================ 辅助

function laneName(lane: ProgramNode['lane']): string {
  return LANES.find((l) => l.id === lane)?.name ?? lane;
}

/**
 * 切队伍颜色时镜像队友禁区（`allyZones` 的时间窗不变，多边形中心对称）。
 *
 * CONTRACT §4.3：ally 区域的坐标是**红队视角**，蓝队视角由前端中心对称得到；
 * 所以切 BLUE 时把 poly 取反，切回 RED 时再取反 —— 用「目标队伍」而不是
 * 「相对当前」做判断，避免来回切换时累积两次取反的错误。
 */
function mirrorProgram(program: ReturnType<typeof useEditor>['program'], team: 'RED' | 'BLUE'): ReturnType<typeof useEditor>['program'] {
  if (program.teamColor === team) return program;
  return {
    ...program,
    teamColor: team,
    allyZones: program.allyZones.map((z) => ({
      ...z,
      poly: z.poly.map(([x, y]) => [-x, -y] as [number, number]),
    })),
  };
}
