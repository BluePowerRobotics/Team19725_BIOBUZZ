/**
 * 应用外壳（**只有骨架**）。
 *
 * 这个文件的责任边界：
 * - 顶栏（程序名 / 保存 / 运行 / 模式切换 / undo-redo）
 * - CSS Grid 五区布局（palette | timeline+field/calib | inspector，加顶栏与状态条）
 * - 给业务组件留**明确的挂载点**（见正文里那几个大写占位注释块）
 *
 * 业务组件由别人填，**不要**在这里写时间轴/字段图/检查器的实现逻辑。
 * 挂载点约定（注释块标记 → 别人的交付位置）：
 * - PALETTE   → src/components/Palette/Palette.tsx
 * - TIMELINE  → src/components/Timeline/Timeline.tsx
 * - FIELD     → src/components/Field/Field.tsx
 * - INSPECTOR → src/components/Inspector/Inspector.tsx
 * - STATUS    → src/components/Status/Status.tsx
 * - CALIB     → src/components/Calib/Calib.tsx
 */

import { useEffect, useRef, useState, type ReactElement } from 'react';
import { AUTONOMOUS_DURATION_MS, IR_VERSION } from './model/ir';
import { useEditor, type EditorMode } from './store/editor';
import { defaultTransportKind } from './transport';

/** 顶栏模式按钮文案 */
const MODES: { id: EditorMode; label: string; hint: string }[] = [
  { id: 'edit', label: '编辑', hint: '拖节点、改参数、连边' },
  { id: 'run', label: '运行', hint: '连机器人、看遥测、回放 trace' },
  { id: 'calib', label: '标定', hint: '标队友位姿 / 采轨迹' },
];

/** 占位块：明确告诉别人这块归谁 */
function Placeholder({
  tag,
  owner,
  hint,
}: {
  tag: string;
  owner: string;
  hint?: string;
}): ReactElement {
  return (
    <div className="placeholder">
      <span className="placeholder-tag">{tag}</span>
      <span className="faint mono" style={{ fontSize: 11 }}>
        {owner}
      </span>
      {hint !== undefined ? <span className="placeholder-hint">{hint}</span> : null}
    </div>
  );
}

export default function App(): ReactElement {
  const {
    program,
    issues,
    durationMs,
    canUndo,
    canRedo,
    state,
    setMode,
    setProgram,
    undo,
    redo,
    markSaved,
    reset,
  } = useEditor();

  const mode = state.mode;
  const errorCount = issues.filter((i) => i.level === 'error').length;
  const warnCount = issues.filter((i) => i.level === 'warning').length;

  // 程序名用本地草稿 + 提交时机（避免每敲一个字符就压一次 undo 栈）
  const [nameDraft, setNameDraft] = useState(program.name);
  const lastName = useRef(program.name);
  useEffect(() => {
    if (program.name !== lastName.current) {
      lastName.current = program.name;
      setNameDraft(program.name);
    }
  }, [program.name]);

  const commitName = (): void => {
    const next = nameDraft.trim();
    if (next === '' || next === program.name) {
      setNameDraft(program.name);
      return;
    }
    setProgram({ ...program, name: next });
  };

  // Ctrl/Cmd+Z / Shift+Z / Y
  useEffect(() => {
    const onKey = (e: KeyboardEvent): void => {
      const target = e.target as HTMLElement | null;
      const tag = target?.tagName;
      const typing =
        tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || target?.isContentEditable === true;
      if (!(e.ctrlKey || e.metaKey)) return;
      const key = e.key.toLowerCase();
      if (key === 'z') {
        if (typing) return;
        e.preventDefault();
        if (e.shiftKey) redo();
        else undo();
      } else if (key === 'y') {
        if (typing) return;
        e.preventDefault();
        redo();
      }
    };
    window.addEventListener('keydown', onKey);
    return () => {
      window.removeEventListener('keydown', onKey);
    };
  }, [undo, redo]);

  return (
    <div className="app-shell">
      {/* ============================================ 顶栏 */}
      <header className="topbar">
        <div className="topbar-brand">
          <span className="brand-mark" aria-hidden="true" />
          <span className="brand-text">Auto Editor</span>
        </div>

        <div className="topbar-program">
          <label className="sr-only" htmlFor="program-name">
            程序名
          </label>
          <input
            id="program-name"
            value={nameDraft}
            spellCheck={false}
            onChange={(e) => {
              setNameDraft(e.target.value);
            }}
            onBlur={commitName}
            onKeyDown={(e) => {
              if (e.key === 'Enter') e.currentTarget.blur();
              else if (e.key === 'Escape') {
                setNameDraft(program.name);
                e.currentTarget.blur();
              }
            }}
          />
          <span className={`badge ${program.teamColor === 'RED' ? 'badge--red' : 'badge--blue'}`}>
            {program.teamColor}
          </span>
          {state.dirty ? <span className="badge badge--dirty">未保存</span> : null}
          {state.savedName !== null ? (
            <span className="faint mono" style={{ fontSize: 11 }}>
              {state.savedName}
            </span>
          ) : null}
        </div>

        <div className="topbar-spacer" />

        <div className="topbar-group">
          <button
            type="button"
            className="btn btn--ghost btn--icon"
            title="撤销 (Ctrl+Z)"
            disabled={!canUndo}
            onClick={undo}
          >
            ↶
          </button>
          <button
            type="button"
            className="btn btn--ghost btn--icon"
            title="重做 (Ctrl+Shift+Z)"
            disabled={!canRedo}
            onClick={redo}
          >
            ↷
          </button>
        </div>

        <span className="topbar-sep" />

        {/* 模式切换 */}
        <div className="segmented" role="tablist" aria-label="模式">
          {MODES.map((m) => (
            <button
              key={m.id}
              type="button"
              role="tab"
              aria-selected={mode === m.id}
              title={m.hint}
              className={mode === m.id ? 'is-active' : ''}
              onClick={() => {
                setMode(m.id);
              }}
            >
              {m.label}
            </button>
          ))}
        </div>

        <span className="topbar-sep" />

        <div className="topbar-group">
          <button type="button" className="btn btn--ghost" title="载入内置示例程序" onClick={reset}>
            重置
          </button>
          <button
            type="button"
            className="btn"
            title="保存到程序列表"
            onClick={() => {
              markSaved(program.name);
            }}
          >
            保存
          </button>
          <button
            type="button"
            className="btn btn--primary"
            title="勾选后再运行（需连接机器人）"
            onClick={() => {
              setMode('run');
            }}
          >
            ▶ 运行
          </button>
        </div>
      </header>

      {/* ============================================ 主区 */}
      <div className="editor-main">
        {/* ---------------------------------------- 左：调色板 */}
        <aside className="panel" aria-label="动作调色板">
          <div className="panel-header">
            <span className="panel-title">Palette</span>
            <span className="faint mono" style={{ fontSize: 10 }}>
              {program.nodes.length} nodes
            </span>
          </div>
          <div className="panel-body panel-body--flush">
            {/* PALETTE */}
            <Placeholder tag="PALETTE" owner="src/components/Palette/Palette.tsx" hint="按分类列 action，支持拖到时间轴 / 双击追加。" />
          </div>
        </aside>

        {/* ---------------------------------------- 中：时间轴 + 场地图 */}
        <div className="editor-center">
          <section className="panel" aria-label="时间轴">
            <div className="panel-header">
              <span className="panel-title">Timeline</span>
              <span className="faint mono" style={{ fontSize: 10 }}>
                {(durationMs / 1000).toFixed(2)}s / {(AUTONOMOUS_DURATION_MS / 1000).toFixed(0)}s ·{' '}
                {state.pxPerMs.toFixed(3)} px/ms
              </span>
            </div>
            <div className="panel-body panel-body--flush" style={{ position: 'relative' }}>
              {/* TIMELINE */}
              <Placeholder tag="TIMELINE" owner="src/components/Timeline/Timeline.tsx" hint="三条泳道 robot/path/ally，拖块改时长，拖块间隙改开始时间。" />
            </div>
          </section>

          <section className="panel" aria-label={mode === 'calib' ? '标定' : '场地'}>
            <div className="panel-header">
              <span className="panel-title">{mode === 'calib' ? 'Calib' : 'Field'}</span>
              <span className="faint mono" style={{ fontSize: 10 }}>
                {mode === 'calib' ? ' teammate poses 推定' : 'inch · 原点场地中心'}
              </span>
            </div>
            <div className="panel-body panel-body--flush" style={{ position: 'relative' }}>
              {mode === 'calib' ? (
                /* CALIB */
                <Placeholder tag="CALIB" owner="src/components/Calib/Calib.tsx" hint="录队友位姿、导出 calib.export。" />
              ) : (
                /* FIELD */
                <Placeholder tag="FIELD" owner="src/components/Field/Field.tsx" hint="144×144 英寸场地，画节点位姿、盟友禁区、机器人轨迹。" />
              )}
            </div>
          </section>
        </div>

        {/* ---------------------------------------- 右：检查器 */}
        <aside className="panel" aria-label="检查器">
          <div className="panel-header">
            <span className="panel-title">Inspector</span>
            <span className="faint mono" style={{ fontSize: 10 }}>
              {errorCount > 0 ? `${errorCount} err` : warnCount > 0 ? `${warnCount} warn` : 'ok'}
            </span>
          </div>
          <div className="panel-body">
            {/* INSPECTOR */}
            <Placeholder tag="INSPECTOR" owner="src/components/Inspector/Inspector.tsx" hint="选中节点：action、参数、时长、出边、校验消息。" />
          </div>
        </aside>
      </div>

      {/* ============================================ 状态条 */}
      <footer className="statusbar">
        {/* STATUS */}
        <span className="status-item">
          <span
            className={`dot ${
              state.linkStatus === 'online' ? 'dot--ok' : state.linkStatus === 'connecting' ? 'dot--warn' : ''
            }`}
          />
          {state.linkStatus === 'online' ? '已连接' : state.linkStatus === 'connecting' ? '连接中' : '未连接'}
        </span>

        <span className="status-item">
          <span className={`badge ${defaultTransportKind() === 'mock' ? 'badge--mock' : 'badge--blue'}`}>
            {state.transportKind === 'mock' ? 'MOCK' : 'WS'}
          </span>
        </span>

        <span className="topbar-sep" />

        <span className="status-item status-item--mono">
          {mode === 'run'
            ? `${(state.playheadMs / 1000).toFixed(2)}s`
            : `${program.nodes.length} nodes · ${program.allyZones.length} zones`}
        </span>

        <span className="status-item status-item--mono">
          时长 {(durationMs / 1000).toFixed(2)}s
        </span>

        <span className="status-item status-item--mono">
          IR v{program.version === undefined ? IR_VERSION : program.version}
        </span>

        <span className="topbar-spacer" />

        <span className="status-item faint mono">{__BUILD_STAMP__}</span>
      </footer>
    </div>
  );
}
