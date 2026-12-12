/**
 * 动作调色板。
 *
 * 数据来源：`registry`（真机由 `registry` 消息填充，离线用 `MOCK_REGISTRY`）。
 * 按 `category` 分组，每组一个可折叠标题 + 计数。
 *
 * 两种「加节点」通道，互不干扰：
 * - **HTML5 拖拽**：卡片 `draggable`，`dataTransfer.setData('application/x-action-id', id)`，
 *   由 `Timeline.tsx` 的泳道 `onDragOver` / `onDrop` 接住（落点位置新建节点）。
 * - **click-to-add**：触摸设备没有 HTML5 drag，打开开关后「点卡片选中 → 点泳道插入」。
 *   这条通道靠 store 里的 `paletteActionId` 传递，泳道点击时读它。
 */

import { useMemo, useState, type DragEvent, type ReactElement } from 'react';
import type { ActionSpec, Registry } from '../../model/spec';
import { asPose, findCategory, groupByCategory } from '../../model/spec';
import type { ParamValue } from '../../model/spec';
import { fmtMs } from '../shared/format';

import './Palette.css';

/** 拖拽时使用的 MIME 类型（Timeline 的 onDrop 读它） */
export const ACTION_MIME = 'application/x-action-id';

/** 纯文本兜底（某些浏览器的 dataTransfer 只让读 text/plain） */
export const ACTION_MIME_TEXT = 'text/plain';

export interface PaletteProps {
  registry: Registry;
  /** 当前选中的 action（click-to-add 模式用） */
  selectedActionId: string | null;
  /** click-to-add 开关状态 */
  clickToAdd: boolean;
  onSelectAction: (actionId: string | null) => void;
  onClickToAddChange: (enabled: boolean) => void;
  /** 双击卡片时直接追加到末尾（不需要拖） */
  onAppend: (actionId: string) => void;
}

/** 时长徽标文案（CONTRACT §2.2：fixed / estimated / open 三种口径） */
function durationBadge(spec: ActionSpec): { text: string; kind: 'fixed' | 'estimated' | 'open' } {
  const d = spec.duration;
  if (d.kind === 'open') {
    return { text: `超时 ${fmtMs(d.timeoutMs ?? d.estimateMs)}`, kind: 'open' };
  }
  if (d.kind === 'estimated') {
    return { text: `预算 ${fmtMs(d.estimateMs)}`, kind: 'estimated' };
  }
  return { text: fmtMs(d.estimateMs), kind: 'fixed' };
}

/** 参数默认值的紧凑摘要（卡片第二行；最多 2 个关键参数） */
function defaultSummary(spec: ActionSpec): string {
  const parts: string[] = [];
  for (const p of spec.params) {
    if (p.hidden === true) continue;
    if (parts.length >= 2) break;
    const v = p.default;
    if (v === undefined) continue;
    parts.push(`${p.key}=${shortValue(p.type, v)}`);
  }
  return parts.join(' · ');
}

/** 单个参数值的短文本 */
function shortValue(_type: string, v: ParamValue): string {
  if (typeof v === 'boolean') return v ? '✓' : '✗';
  if (typeof v === 'number') return String(v);
  if (typeof v === 'string') return v === '' ? '—' : v;
  if (Array.isArray(v)) return `${v.length} 点`;
  const pose = asPose(v);
  if (pose !== null) return `${pose.x},${pose.y}`;
  return '';
}

/** 模糊匹配：名称或 id 里包含任一 token（大小写不敏感） */
function matches(spec: ActionSpec, q: string): boolean {
  if (q === '') return true;
  const hay = `${spec.name} ${spec.id} ${spec.category}`.toLowerCase();
  return q
    .toLowerCase()
    .split(/\s+/)
    .filter((t) => t !== '')
    .every((t) => hay.includes(t));
}

export default function Palette({
  registry,
  selectedActionId,
  clickToAdd,
  onSelectAction,
  onClickToAddChange,
  onAppend,
}: PaletteProps): ReactElement {
  const [query, setQuery] = useState('');
  /** 折叠的 category id */
  const [collapsed, setCollapsed] = useState<Record<string, boolean>>({});

  const groups = useMemo(() => {
    const filtered: Registry = { ...registry, actions: registry.actions.filter((a) => matches(a, query)) };
    return groupByCategory(filtered);
  }, [registry, query]);

  const total = groups.reduce((n, g) => n + g.actions.length, 0);

  const toggle = (id: string): void => {
    setCollapsed((prev) => ({ ...prev, [id]: prev[id] !== true }));
  };

  return (
    <div className="palette">
      {/* ---------------------------------------- 顶部工具条 */}
      <div className="pal-tools">
        <div className="pal-search">
          <span className="pal-search-icon" aria-hidden="true">
            ⌕
          </span>
          <input
            type="search"
            value={query}
            spellCheck={false}
            placeholder="搜索 action / id"
            aria-label="搜索动作"
            onChange={(e) => {
              setQuery(e.target.value);
            }}
          />
          {query !== '' ? (
            <button
              type="button"
              className="pal-search-clear"
              title="清除搜索"
              onClick={() => {
                setQuery('');
              }}
            >
              ×
            </button>
          ) : null}
        </div>

        <label className="pal-mode" title="触摸设备没有 HTML5 拖拽，用「点卡片 → 点泳道」插入">
          <input
            type="checkbox"
            checked={clickToAdd}
            onChange={(e) => {
              onClickToAddChange(e.target.checked);
            }}
          />
          <span>点选插入</span>
        </label>
      </div>

      {clickToAdd ? (
        <div className="pal-hint">
          点卡片选中，再点时间轴泳道插入{selectedActionId === null ? '（尚未选中）' : ''}
        </div>
      ) : null}

      {/* ---------------------------------------- 分组列表 */}
      <div className="pal-list">
        {total === 0 ? (
          <div className="pal-empty">
            没有匹配 <span className="mono">{query}</span> 的动作
          </div>
        ) : null}

        {groups.map(({ category, actions }) => {
          const isCollapsed = collapsed[category.id] === true;
          return (
            <section key={category.id} className="pal-group">
              <button
                type="button"
                className="pal-group-head"
                aria-expanded={!isCollapsed}
                onClick={() => {
                  toggle(category.id);
                }}
              >
                <span className="pal-caret" aria-hidden="true">
                  {isCollapsed ? '▸' : '▾'}
                </span>
                <span
                  className="pal-swatch"
                  aria-hidden="true"
                  style={{ ['--cat-color' as string]: category.color }}
                />
                <span className="pal-group-name">{category.name}</span>
                <span className="pal-group-count mono">{actions.length}</span>
              </button>

              {!isCollapsed ? (
                <div className="pal-cards">
                  {actions.map((spec) => (
                    <ActionCard
                      key={spec.id}
                      spec={spec}
                      color={category.color}
                      selected={selectedActionId === spec.id}
                      onSelect={() => {
                        onSelectAction(selectedActionId === spec.id ? null : spec.id);
                      }}
                      onAppend={() => {
                        onAppend(spec.id);
                      }}
                    />
                  ))}
                </div>
              ) : null}
            </section>
          );
        })}
      </div>
    </div>
  );
}

// ============================================================ 卡片

interface ActionCardProps {
  spec: ActionSpec;
  color: string;
  selected: boolean;
  onSelect: () => void;
  onAppend: () => void;
}

function ActionCard({ spec, color, selected, onSelect, onAppend }: ActionCardProps): ReactElement {
  const badge = durationBadge(spec);
  const summary = defaultSummary(spec);

  const onDragStart = (e: DragEvent<HTMLDivElement>): void => {
    e.dataTransfer.setData(ACTION_MIME, spec.id);
    // 兜底：Firefox / 某些环境只认 text/plain
    e.dataTransfer.setData(ACTION_MIME_TEXT, spec.id);
    e.dataTransfer.effectAllowed = 'copy';
    e.currentTarget.classList.add('is-dragging');
  };

  const onDragEnd = (e: DragEvent<HTMLDivElement>): void => {
    e.currentTarget.classList.remove('is-dragging');
  };

  const classes = ['pal-card'];
  if (selected) classes.push('is-selected');
  if (badge.kind === 'open') classes.push('pal-card--open');

  return (
    <div
      className={classes.join(' ')}
      draggable
      role="button"
      tabIndex={0}
      title={`${spec.name}\n${spec.id}\n${spec.doc ?? ''}\n拖到时间轴泳道，或双击直接追加`}
      style={{ ['--cat-color' as string]: color }}
      onClick={onSelect}
      onDoubleClick={onAppend}
      onKeyDown={(e) => {
        if (e.key === 'Enter' || e.key === ' ') {
          e.preventDefault();
          onAppend();
        }
      }}
      onDragStart={onDragStart}
      onDragEnd={onDragEnd}
    >
      <span className="pal-card-name">{spec.name}</span>
      <span className={`pal-dur pal-dur--${badge.kind}`}>{badge.text}</span>
      {summary !== '' ? <span className="pal-card-sub mono">{summary}</span> : null}
    </div>
  );
}

/** 供 Timeline 的 onDrop 使用：从 dataTransfer 里取 action id */
export function readActionIdFromDrop(dt: DataTransfer): string | null {
  const direct = dt.getData(ACTION_MIME);
  if (direct !== '') return direct;
  const text = dt.getData(ACTION_MIME_TEXT);
  return text !== '' ? text : null;
}

/** category 颜色查询（Timeline 给新建的泳道块上色时也可能要用） */
export function actionColor(registry: Registry, spec: ActionSpec): string {
  return findCategory(registry, spec.category)?.color ?? '#64748b';
}
