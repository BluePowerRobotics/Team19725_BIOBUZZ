import { useEffect, useState } from 'react';
import type { ParamSpec, ParamValue } from '../ir/types';
import { normalizeParamValue } from '../ir/paramSpec';

type SpecLike = Pick<ParamSpec, 'type' | 'min' | 'max' | 'step' | 'options' | 'unit'>;

export function coerceParamValue(spec: SpecLike, raw: unknown): ParamValue {
  return normalizeParamValue(spec, raw);
}

function errorMessage(error: unknown): string {
  return error instanceof Error ? error.message : String(error);
}

/**
 * A compact control generated from ParamSpec metadata. Numbers and integers
 * are committed on blur/Enter; out-of-range or malformed input is rejected and
 * the visible draft snaps back to the last accepted value.
 */
export function ParamControl({
  spec,
  value,
  onChange,
  onInvalid,
  disabled = false,
  placeholder,
  compact = false,
}: {
  spec: SpecLike;
  value: ParamValue | undefined;
  onChange: (value: ParamValue) => void;
  onInvalid?: (message: string) => void;
  disabled?: boolean;
  placeholder?: string;
  compact?: boolean;
}) {
  const [draft, setDraft] = useState(value === undefined ? '' : String(value));

  useEffect(() => {
    setDraft(value === undefined ? '' : String(value));
  }, [value]);

  const reject = (message: string) => {
    onInvalid?.(message);
    setDraft(value === undefined ? '' : String(value));
  };

  if (spec.type === 'boolean') {
    return (
      <label className={`param-check ${disabled ? 'disabled' : ''}`}>
        <input
          type="checkbox"
          checked={Boolean(value)}
          disabled={disabled}
          onChange={(event) => onChange(event.target.checked)}
        />
        <span>{value ? 'true' : 'false'}</span>
      </label>
    );
  }

  if (spec.type === 'enum') {
    const options = spec.options ?? [];
    return (
      <select
        className={`input ${compact ? 'input-compact' : ''}`}
        value={String(value ?? '')}
        disabled={disabled}
        onChange={(event) => {
          try {
            onChange(normalizeParamValue(spec, event.target.value));
          } catch (error) {
            reject(errorMessage(error));
          }
        }}
      >
        {!options.includes(String(value ?? '')) && <option value={String(value ?? '')}>{String(value ?? '—')}</option>}
        {options.map((option) => (
          <option key={option} value={option}>
            {option}
          </option>
        ))}
      </select>
    );
  }

  if (spec.type === 'string') {
    return (
      <input
        className={`input ${compact ? 'input-compact' : ''}`}
        value={draft}
        placeholder={placeholder}
        disabled={disabled}
        onChange={(event) => {
          const next = event.target.value;
          setDraft(next);
          onChange(next);
        }}
      />
    );
  }

  const commit = () => {
    const trimmed = draft.trim();
    if (trimmed === '') {
      if (value !== undefined) reject('请输入数值');
      return;
    }
    const parsed = Number(trimmed);
    if (!Number.isFinite(parsed)) {
      reject('不是有效数字');
      return;
    }
    try {
      const next = normalizeParamValue(spec, parsed);
      if (next !== value) onChange(next);
      setDraft(String(next));
    } catch (error) {
      reject(errorMessage(error));
    }
  };

  return (
    <span className="param-number">
      <input
        className={`input num ${compact ? 'input-compact' : ''}`}
        value={draft}
        inputMode="decimal"
        placeholder={placeholder}
        disabled={disabled}
        onChange={(event) => setDraft(event.target.value)}
        onBlur={commit}
        onKeyDown={(event) => {
          if (event.key === 'Enter') {
            event.preventDefault();
            (event.target as HTMLInputElement).blur();
          }
          if (event.key === 'Escape') {
            setDraft(value === undefined ? '' : String(value));
          }
        }}
      />
      {spec.unit && <span className="unit">{spec.unit}</span>}
    </span>
  );
}
