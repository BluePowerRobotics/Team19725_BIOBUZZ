/**
 * 参数编辑器 —— **完全由 `ActionSpec.params` 驱动**（不写死任何 action 的字段）。
 *
 * 控件映射（`model/spec.controlFor`）：
 * - `number`   → 数字输入；spec 声明了 min/max 时额外给一条 range 滑块
 * - `int`      → 整数输入
 * - `bool`     → 开关
 * - `enum`     → 下拉
 * - `pose`     → x / y / heading 三个数字输入 + 「从场上取点」（占位）
 * - `poseList` → 只读点数 + 提示（在场地里编辑交给 Field 组件的实现者）
 * - `expression` → 文本框，实时 `validateExpr` 校验
 * - `text`     → 文本框
 *
 * **参数关联**：number / int / pose 的每个分量旁边有一个「ƒx」小开关，
 * 打开后输入框接受 `=表达式` 形式（`allowExpr` 为 false 的参数不显示该开关）。
 */

import { useEffect, useRef, useState, type ReactElement } from 'react';
import type { ParamSpec, ParamType, ParamValue, PoseValue } from '../../model/spec';
import { asPose, paramAllowsExpr, validateParamValue } from '../../model/spec';
import { validateExpr } from '../../model/expr';
import { tightNumber } from '../shared/format';

export interface ParamEditorProps {
  /** 参数声明 */
  spec: ParamSpec;
  /** 当前值 */
  value: ParamValue | undefined;
  /** 值变化（`coalesceKey` 用于拖滑块时合并 undo） */
  onChange: (value: ParamValue, coalesceKey?: string) => void;
  /** 「从场上取点」回调（占位实现由父级给） */
  onPickPose?: (key: string) => void;
}

/** 受控文本输入的本地草稿：允许「输入到一半」的非法中间态 */
function useDraft(external: string): [string, (s: string) => void, () => void] {
  const [draft, setDraft] = useState(external);
  const last = useRef(external);
  useEffect(() => {
    if (external !== last.current) {
      last.current = external;
      setDraft(external);
    }
  }, [external]);
  const reset = (): void => {
    setDraft(last.current);
  };
  return [draft, setDraft, reset];
}

export default function ParamEditor({ spec, value, onChange, onPickPose }: ParamEditorProps): ReactElement {
  const error = validateParamValue(spec, value);
  const label = (
    <div className="insp-param-label">
      <span className="insp-param-name">{spec.label}</span>
      <span className="insp-param-key mono">{spec.key}</span>
      {spec.unit !== undefined ? <span className="insp-param-unit">{spec.unit}</span> : null}
    </div>
  );

  const body = ((): ReactElement => {
    switch (spec.type) {
      case 'number':
        return <NumberField spec={spec} value={value} onChange={onChange} integer={false} />;
      case 'int':
        return <NumberField spec={spec} value={value} onChange={onChange} integer />;
      case 'bool':
        return (
          <label className="insp-switch">
            <input
              type="checkbox"
              checked={value === true}
              onChange={(e) => {
                onChange(e.target.checked);
              }}
            />
            <span className="insp-switch-track" aria-hidden="true">
              <span className="insp-switch-knob" />
            </span>
            <span className="insp-switch-text">{value === true ? '开' : '关'}</span>
          </label>
        );
      case 'enum':
        return (
          <select
            className="insp-select"
            value={typeof value === 'string' ? value : String(spec.default ?? '')}
            onChange={(e) => {
              onChange(e.target.value);
            }}
          >
            {(spec.options ?? []).map((o) => (
              <option key={o.value} value={o.value}>
                {o.label}
              </option>
            ))}
          </select>
        );
      case 'teamColor':
        return (
          <div className="insp-segmented">
            {(['RED', 'BLUE'] as const).map((c) => (
              <button
                key={c}
                type="button"
                className={value === c ? 'is-active' : ''}
                onClick={() => {
                  onChange(c);
                }}
              >
                {c}
              </button>
            ))}
          </div>
        );
      case 'pose':
        return <PoseField spec={spec} value={value} onChange={onChange} onPickPose={onPickPose} />;
      case 'poseList':
        return <PoseListField value={value} />;
      case 'expression':
        return <ExpressionField value={value} onChange={onChange} label="表达式" />;
    }
  })();

  return (
    <div className={`insp-param${error !== null ? ' has-error' : ''}`}>
      {label}
      {body}
      {spec.doc !== undefined ? <div className="insp-param-doc">{spec.doc}</div> : null}
      {error !== null ? <div className="insp-param-error">{error}</div> : null}
    </div>
  );
}

// ============================================================ number / int

interface NumberFieldProps {
  spec: ParamSpec;
  value: ParamValue | undefined;
  integer: boolean;
  onChange: (value: ParamValue, coalesceKey?: string) => void;
}

function NumberField({ spec, value, integer, onChange }: NumberFieldProps): ReactElement {
  /** 当前是否是「表达式」模式 */
  const exprMode = typeof value === 'string' && value.startsWith('=');
  const numeric = typeof value === 'number' ? value : undefined;
  const [draft, setDraft, resetDraft] = useDraft(
    exprMode && typeof value === 'string' ? value : numeric === undefined ? '' : tightNumber(numeric),
  );
  const allowsExpr = paramAllowsExpr(spec) && spec.type !== 'expression';
  const useSlider = numeric !== undefined && spec.min !== undefined && spec.max !== undefined;

  const commit = (raw: string): void => {
    const text = raw.trim();
    if (text === '') {
      resetDraft();
      return;
    }
    if (text.startsWith('=')) {
      if (!allowsExpr) {
        resetDraft();
        return;
      }
      const err = validateExpr(text.slice(1));
      if (err !== null) return; // 留草稿，让用户继续改
      onChange(text);
      return;
    }
    const n = Number(text);
    if (!Number.isFinite(n)) {
      resetDraft();
      return;
    }
    const v = integer ? Math.round(n) : n;
    onChange(v);
  };

  return (
    <div className="insp-num-row">
      <input
        className={`insp-input mono${exprMode ? ' is-expr' : ''}`}
        value={draft}
        spellCheck={false}
        inputMode={exprMode ? 'text' : 'decimal'}
        placeholder={exprMode ? '=表达式' : undefined}
        onChange={(e) => {
          setDraft(e.target.value);
        }}
        onBlur={(e) => {
          commit(e.target.value);
        }}
        onKeyDown={(e) => {
          if (e.key === 'Enter') e.currentTarget.blur();
          else if (e.key === 'Escape') {
            resetDraft();
            e.currentTarget.blur();
          }
        }}
      />

      {/* ƒx 开关：切到表达式模式 */}
      {allowsExpr ? (
        <button
          type="button"
          className={`insp-fx${exprMode ? ' is-on' : ''}`}
          title={exprMode ? '切回字面量（参数关联：表达式）' : '改为表达式（可用 @prev.* / min / max）'}
          onClick={() => {
            if (exprMode) {
              onChange(spec.default !== undefined && typeof spec.default === 'number' ? spec.default : 0);
              return;
            }
            onChange('=');
            setDraft('=');
          }}
        >
          ƒx
        </button>
      ) : null}

      {useSlider ? (
        <input
          className="insp-range"
          type="range"
          min={spec.min}
          max={spec.max}
          step={spec.step ?? (integer ? 1 : 0.1)}
          value={numeric}
          onChange={(e) => {
            const n = Number(e.target.value);
            onChange(integer ? Math.round(n) : n, `param:${spec.key}`);
          }}
        />
      ) : null}
    </div>
  );
}

// ============================================================ pose

interface PoseFieldProps {
  spec: ParamSpec;
  value: ParamValue | undefined;
  onChange: (value: ParamValue, coalesceKey?: string) => void;
  onPickPose?: (key: string) => void;
}

function PoseField({ spec, value, onChange, onPickPose }: PoseFieldProps): ReactElement {
  const pose: PoseValue = asPose(value) ?? { x: 0, y: 0, heading: 0 };
  const allowsExpr = paramAllowsExpr(spec);

  const update = (patch: Partial<PoseValue>, key: string): void => {
    onChange({ ...pose, ...patch }, `pose:${key}`);
  };

  /** 每个分量：字面量输入 + ƒx 开关（表达式模式下值是 `=...` 字符串，存不进 PoseValue） */
  const component = (key: 'x' | 'y' | 'heading', axisLabel: string, unit: string): ReactElement => (
    <div className="insp-pose-axis" key={key}>
      <span className="insp-pose-axis-label">{axisLabel}</span>
      <input
        className="insp-input mono"
        value={tightNumber(pose[key])}
        inputMode="decimal"
        onChange={(e) => {
          const n = Number(e.target.value);
          if (!Number.isFinite(n)) return;
          update({ [key]: n } as Partial<PoseValue>, `${spec.key}.${key}`);
        }}
      />
      <span className="insp-pose-unit faint">{unit}</span>
    </div>
  );

  return (
    <div className="insp-pose">
      <div className="insp-num-row">
        {component('x', 'x', 'in')}
        {component('y', 'y', 'in')}
      </div>
      <div className="insp-num-row">
        {component('heading', 'θ', 'rad')}
        <button
          type="button"
          className="btn btn--sm btn--ghost insp-pick"
          title="从场上取点（占位：接入 Field 的拾取后生效）"
          onClick={() => {
            onPickPose?.(spec.key);
          }}
        >
          从场上取点
        </button>
      </div>
      {allowsExpr ? (
        <div className="insp-pose-hint faint">
          位姿按分量存储；若需要关联其它节点的输出，请改用 <span className="mono">motion.gotoPose</span> 的
          <span className="mono"> waypoints</span> 或自建表达式参数。
        </div>
      ) : null}
    </div>
  );
}

// ============================================================ poseList

function PoseListField({ value }: { value: ParamValue | undefined }): ReactElement {
  const list = Array.isArray(value) ? value : [];
  return (
    <div className="insp-poselist">
      <span className="insp-poselist-count mono">{list.length} 个点</span>
      <span className="faint">点位列表在场地视图里编辑（本面板只读）</span>
      {list.length > 0 ? (
        <div className="insp-poselist-items mono">
          {list.slice(0, 6).map((p, i) => {
            const pose = asPose(p);
            return (
              <span key={i} className="insp-poselist-item">
                {pose === null ? '?' : `${tightNumber(pose.x)},${tightNumber(pose.y)}`}
              </span>
            );
          })}
          {list.length > 6 ? <span className="insp-poselist-item">…</span> : null}
        </div>
      ) : null}
    </div>
  );
}

// ============================================================ expression

interface ExpressionFieldProps {
  value: ParamValue | undefined;
  onChange: (value: ParamValue, coalesceKey?: string) => void;
  label: string;
}

function ExpressionField({ value, onChange, label }: ExpressionFieldProps): ReactElement {
  const text = typeof value === 'string' ? value : '';
  const [draft, setDraft] = useDraft(text);
  const err = draft.trim() === '' ? null : validateExpr(draft);

  return (
    <div className={`insp-expr${err !== null ? ' has-error' : ''}`}>
      <textarea
        className="insp-input insp-textarea mono"
        value={draft}
        spellCheck={false}
        rows={2}
        placeholder="例如 @prev.shots + START_SHOTS"
        aria-label={label}
        onChange={(e) => {
          setDraft(e.target.value);
          // 实时写回：表达式是字符串，非法中间态也让 store 记住（红框提示）
          onChange(e.target.value);
        }}
      />
      {err !== null ? <div className="insp-param-error">表达式错误：{err}</div> : null}
      <div className="insp-param-doc">
        可用 <span className="mono">@prev.*</span>、四则运算、<span className="mono">min/max/abs/clamp/round</span>
        ；保存时才求值。
      </div>
      <button
        type="button"
        className="btn btn--sm btn--ghost"
        title="把当前草稿格式化校验一遍"
        onClick={() => {
          void (draft.trim() === '' ? null : validateExpr(draft));
        }}
      >
        校验表达式
      </button>
    </div>
  );
}

/** 参数类型的可读名（给分组标题用） */
export function paramTypeLabel(type: ParamType): string {
  switch (type) {
    case 'number':
      return '数值';
    case 'int':
      return '整数';
    case 'bool':
      return '开关';
    case 'enum':
      return '枚举';
    case 'pose':
      return '位姿';
    case 'poseList':
      return '位姿列表';
    case 'teamColor':
      return '队伍';
    case 'expression':
      return '表达式';
  }
}
