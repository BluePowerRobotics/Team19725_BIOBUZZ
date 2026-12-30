import { useMemo, useState } from 'react';
import { groupActions } from '../store/StudioStore';
import { useStudio, useStudioStore } from '../store/StudioContext';
import { categoryLabel } from '../timeline/model';
import { Badge, Empty, Panel } from './controls';

export function ActionPalette() {
  const store = useStudioStore();
  const state = useStudio();
  const [query, setQuery] = useState('');
  const [collapsed, setCollapsed] = useState<Record<string, boolean>>({});
  const groups = useMemo(() => {
    const q = query.trim().toLowerCase();
    const actions = q
      ? state.registry.filter((action) =>
          [action.id, action.title, action.description, action.category].some((field) =>
            (field ?? '').toLowerCase().includes(q),
          ),
        )
      : state.registry;
    return groupActions(actions);
  }, [query, state.registry]);

  return (
    <Panel title="动作面板" subtitle={`${state.registry.length} 个内置动作 · 来自机器人 registry`} className="palette">
      <input
        className="input search"
        placeholder="搜索动作 / id / 描述…"
        value={query}
        onChange={(event) => setQuery(event.target.value)}
      />
      <div className="palette-list">
        {groups.length === 0 && <Empty>没有匹配的动作</Empty>}
        {groups.map((group) => {
          const isCollapsed = collapsed[group.category];
          return (
            <div className="palette-group" key={group.category}>
              <button
                className="palette-group-head"
                onClick={() => setCollapsed((prev) => ({ ...prev, [group.category]: !prev[group.category] }))}
              >
                <span>{isCollapsed ? '▸' : '▾'}</span>
                <span>{categoryLabel(group.category)}</span>
                <Badge tone="muted">{group.actions.length}</Badge>
              </button>
              {!isCollapsed &&
                group.actions.map((action) => (
                  <button
                    key={action.id}
                    className="palette-item"
                    title={`${action.description}\n${action.id}\n参数: ${
                      action.params.length
                    }\n事件: ${action.events.join(', ')}`}
                    onClick={() => store.addNode(action.id)}
                  >
                    <span className="palette-item-main">
                      <span className="palette-item-title">{action.title}</span>
                      <span className="palette-item-id mono">{action.id}</span>
                      <span className="palette-item-desc">{action.description}</span>
                    </span>
                    <span className="palette-item-plus">＋</span>
                  </button>
                ))}
            </div>
          );
        })}
      </div>
      <div className="palette-foot">
        点选动作会添加为节点，并插入到当前选中节点之后。所有动作与参数都来自 registry 元数据。
      </div>
    </Panel>
  );
}
