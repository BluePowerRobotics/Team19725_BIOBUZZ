/**
 * 应用外壳。
 *
 * 责任边界：
 * - 顶栏左半（品牌）+ 右半交给 `components/Toolbar.tsx`
 * - CSS Grid 五区布局（palette | timeline+field/calib | inspector，加顶栏与状态条）
 * - 挂载各业务组件
 *
 * 挂载点约定：
 * - PALETTE   → src/components/Palette/Palette.tsx
 * - TIMELINE  → src/components/Timeline/Timeline.tsx
 * - FIELD     → src/components/Field/Field.tsx（经 RunMount.FieldMount）
 * - INSPECTOR → src/components/Inspector/Inspector.tsx
 * - STATUS    → src/components/Status/Status.tsx（经 RunMount.StatusMount）
 * - CALIB     → src/components/Calib/CalibPanel.tsx（经 RunMount.CalibMount）
 */

import { useEffect, type ReactElement } from 'react';
import { AUTONOMOUS_DURATION_MS, IR_VERSION } from './model/ir';
import { useEditor } from './store/editor';
import { defaultTransportKind } from './transport';
// 运行态 / 标定 / 场地 —— 自带传输桥与状态，App 只需挂几个 Mount
import { CalibMount, FieldMount, RunStandalone, RuntimeProvider, StatusMount } from './components/RunMount';
import Toolbar from './components/Toolbar';
import Palette from './components/Palette/Palette';
import Timeline from './components/Timeline/Timeline';
import Inspector from './components/Inspector/Inspector';

export default function App(): ReactElement {
  const { program, issues, durationMs, state, registry, setPaletteAction, setClickToAdd, addNode, undo, redo } =
    useEditor();

  const mode = state.mode;
  const errorCount = issues.filter((i) => i.level === 'error').length;
  const warnCount = issues.filter((i) => i.level === 'warning').length;

  // Ctrl/Cmd+Z / Shift+Z / Y（输入框内不拦截）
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
    <RuntimeProvider>
      <div className="app-shell">
      {/* ============================================ 顶栏 */}
      <header className="topbar">
        <div className="topbar-brand">
          <span className="brand-mark" aria-hidden="true" />
          <span className="brand-text">Auto Editor</span>
        </div>

        <Toolbar />
      </header>

      {/* ============================================ 主区 */}
      {/* run/calib 是「看」的界面：调色板和检查器在那里用不上，却会抢走高度，
          导致状态机节点列表被压成一条、滚不动。所以这两个模式整块让给它们。 */}
      <div className={`editor-main${mode === 'edit' ? '' : ' editor-main--focus'}`}>
        {/* ---------------------------------------- 左：调色板 */}
        <aside className="panel" aria-label="动作调色板">
          <div className="panel-header">
            <span className="panel-title">Palette</span>
            <span className="faint mono" style={{ fontSize: 10 }}>
              {registry.actions.length} actions
            </span>
          </div>
          <div className="panel-body panel-body--flush">
            <Palette
              registry={registry}
              selectedActionId={state.paletteActionId}
              clickToAdd={state.clickToAdd}
              onSelectAction={setPaletteAction}
              onClickToAddChange={setClickToAdd}
              onAppend={(actionId) => {
                addNode(undefined, actionId, 'robot');
              }}
            />
          </div>
        </aside>

        {/* ---------------------------------------- 中：时间轴 + 场地图 */}
        <div className={`editor-center${mode === 'edit' ? '' : ' editor-center--focus'}`}>
          {/* 时间轴只在编辑模式出现：run/calib 时它占的那一整行正是状态机被压扁的元凶 */}
          <section className="panel panel-timeline" aria-label="时间轴" hidden={mode !== 'edit'}>
            <div className="panel-header">
              <span className="panel-title">Timeline</span>
              <span className="faint mono" style={{ fontSize: 10 }}>
                {(durationMs / 1000).toFixed(2)}s / {(AUTONOMOUS_DURATION_MS / 1000).toFixed(0)}s ·{' '}
                {state.pxPerMs.toFixed(3)} px/ms
              </span>
            </div>
            <div className="panel-body panel-body--flush" style={{ position: 'relative' }}>
              {/* TIMELINE */}
              <Timeline />
            </div>
          </section>

          <section className="panel panel-stage" aria-label={mode === 'calib' ? '标定' : mode === 'run' ? '运行' : '场地'}>
            <div className="panel-header">
              <span className="panel-title">{mode === 'calib' ? 'Calib' : mode === 'run' ? 'Run' : 'Field'}</span>
              <span className="faint mono" style={{ fontSize: 10 }}>
                {mode === 'calib' ? ' teammate poses 推定' : 'inch · 原点场地中心'}
              </span>
            </div>
            <div className="panel-body panel-body--flush" style={{ position: 'relative' }}>
              {/* FIELD / CALIB 挂载点：
                  - edit → 只看场地（FieldMount）
                  - run  → RunView 复合体（左状态 / 下回放 / 右场地）
                  - calib→ 标定面板（CalibMount） */}
              {mode === 'run' ? (
                <RunStandalone className="run-view--nested" />
              ) : mode === 'calib' ? (
                <CalibMount />
              ) : (
                <FieldMount />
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
          <div className="panel-body panel-body--flush">
            <Inspector />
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

        <StatusMount />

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
    </RuntimeProvider>
  );
}
