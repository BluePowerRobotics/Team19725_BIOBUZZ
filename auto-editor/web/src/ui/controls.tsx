import { useEffect, useState, type CSSProperties, type MouseEvent, type ReactNode } from 'react';

export function Panel({
  title,
  subtitle,
  actions,
  children,
  className = '',
  style,
}: {
  title?: ReactNode;
  subtitle?: ReactNode;
  actions?: ReactNode;
  children: ReactNode;
  className?: string;
  style?: CSSProperties;
}) {
  return (
    <section className={`panel ${className}`} style={style}>
      {(title || actions) && (
        <div className="panel-head">
          <div>
            {title && <div className="panel-title">{title}</div>}
            {subtitle && <div className="panel-sub">{subtitle}</div>}
          </div>
          {actions && <div className="panel-actions">{actions}</div>}
        </div>
      )}
      <div className="panel-body">{children}</div>
    </section>
  );
}

export function Badge({
  tone = 'neutral',
  pulse = false,
  children,
}: {
  tone?: 'neutral' | 'ok' | 'warn' | 'danger' | 'accent' | 'muted';
  pulse?: boolean;
  children: ReactNode;
}) {
  return <span className={`badge badge-${tone}${pulse ? ' pulse' : ''}`}>{children}</span>;
}

export function Empty({ children }: { children: ReactNode }) {
  return <div className="empty">{children}</div>;
}

export function DraftText({
  value,
  onCommit,
  placeholder,
  className = '',
  disabled = false,
  mono = false,
  onClick,
}: {
  value: string;
  onCommit: (value: string) => void;
  placeholder?: string;
  className?: string;
  disabled?: boolean;
  mono?: boolean;
  onClick?: (event: MouseEvent<HTMLInputElement>) => void;
}) {
  const [draft, setDraft] = useState(value);
  useEffect(() => setDraft(value), [value]);
  const commit = () => {
    if (draft !== value) onCommit(draft);
  };
  return (
    <input
      className={`input ${mono ? 'mono' : ''} ${className}`}
      value={draft}
      placeholder={placeholder}
      disabled={disabled}
      onClick={onClick}
      onChange={(event) => setDraft(event.target.value)}
      onBlur={commit}
      onKeyDown={(event) => {
        if (event.key === 'Enter') {
          event.preventDefault();
          (event.target as HTMLInputElement).blur();
        }
        if (event.key === 'Escape') setDraft(value);
      }}
    />
  );
}

export function DraftNumber({
  value,
  onCommit,
  onEmpty,
  min,
  max,
  step,
  disabled = false,
  placeholder,
  className = '',
  title,
}: {
  value: number | null | undefined;
  onCommit: (value: number) => void;
  onEmpty?: () => void;
  min?: number;
  max?: number;
  step?: number | string;
  disabled?: boolean;
  placeholder?: string;
  className?: string;
  title?: string;
}) {
  const textValue = value === null || value === undefined || !Number.isFinite(value) ? '' : String(value);
  const [draft, setDraft] = useState(textValue);
  useEffect(() => setDraft(textValue), [textValue]);
  const commit = () => {
    if (draft.trim() === '') {
      if (onEmpty) onEmpty();
      else setDraft(textValue);
      return;
    }
    const parsed = Number(draft);
    if (!Number.isFinite(parsed)) {
      setDraft(textValue);
      return;
    }
    if (parsed !== value) onCommit(parsed);
  };
  return (
    <input
      className={`input num ${className}`}
      value={draft}
      inputMode="decimal"
      title={title}
      placeholder={placeholder}
      disabled={disabled}
      onChange={(event) => setDraft(event.target.value)}
      onBlur={commit}
      onKeyDown={(event) => {
        if (event.key === 'Enter') {
          event.preventDefault();
          (event.target as HTMLInputElement).blur();
        }
        if (event.key === 'Escape') setDraft(textValue);
      }}
      data-min={min}
      data-max={max}
      data-step={step}
    />
  );
}

export function Toggle({
  checked,
  onChange,
  label,
  disabled = false,
}: {
  checked: boolean;
  onChange: (checked: boolean) => void;
  label: ReactNode;
  disabled?: boolean;
}) {
  return (
    <label className={`toggle ${disabled ? 'disabled' : ''}`}>
      <input
        type="checkbox"
        checked={checked}
        disabled={disabled}
        onChange={(event) => onChange(event.target.checked)}
      />
      <span>{label}</span>
    </label>
  );
}

export function JsonBlock({ value, maxHeight }: { value: unknown; maxHeight?: number }) {
  return (
    <pre className="json" style={maxHeight ? { maxHeight } : undefined}>
      {JSON.stringify(value, null, 2)}
    </pre>
  );
}
