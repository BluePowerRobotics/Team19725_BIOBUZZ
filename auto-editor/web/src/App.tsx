import { useEffect, useMemo, useRef, useState } from 'react';
import { DEFAULT_PACKAGE } from './ir/constants';
import type { JavaSourcePayload } from './ir/types';
import { suggestClassName } from './codegen/javaPrinter';
import { useStudio, useStudioStore } from './store/StudioContext';
import { ActionPalette } from './ui/ActionPalette';
import { Badge, JsonBlock } from './ui/controls';
import { Inspector } from './ui/Inspector';
import { ProgramEditor } from './ui/ProgramEditor';
import { Timeline } from './ui/Timeline';
import { VisualizerView } from './ui/VisualizerView';
import { DashboardPanel } from './ui/DashboardPanel';
import { copyText, downloadText, readFileText, safeFileName } from './ui/files';

type MainView = 'program' | 'timeline' | 'visualizer' | 'dashboard';

const VIEWS: Array<[MainView, string, string]> = [
  ['program', '程序编辑', '节点 / 边 / 参数'],
  ['timeline', '时间轴', '路径泳道'],
  ['visualizer', '可视化器', 'RR 路径编辑'],
  ['dashboard', '机器人控制', '8000 OpMode / 手柄 / 配置'],
];

function statusLabel(status: string): string {
  if (status === 'online') return '在线';
  if (status === 'connecting') return '连接中…';
  if (status === 'offline') return '离线（只读）';
  return '未连接';
}

// ------------------------------------------------------------------ dialogs

function Modal({
  title,
  children,
  onClose,
  wide = false,
}: {
  title: string;
  children: React.ReactNode;
  onClose: () => void;
  wide?: boolean;
}) {
  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.key === 'Escape') onClose();
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [onClose]);
  return (
    <div className="modal-backdrop" onMouseDown={(event) => event.target === event.currentTarget && onClose()}>
      <div className={`modal ${wide ? 'modal-wide' : ''}`} role="dialog" aria-modal="true">
        <div className="modal-head">
          <div className="modal-title">{title}</div>
          <button className="btn btn-ghost btn-small" onClick={onClose}>
            ✕
          </button>
        </div>
        <div className="modal-body">{children}</div>
      </div>
    </div>
  );
}

function JavaExportDialog({
  source,
  programName,
  onClose,
}: {
  source: JavaSourcePayload;
  programName: string;
  onClose: () => void;
}) {
  const store = useStudioStore();
  const [copied, setCopied] = useState(false);
  return (
    <Modal title="Java 导出" onClose={onClose} wide>
      <div className="kv-grid">
        <div className="kv">
          <span className="k">package</span>
          <span className="v mono">{source.packageName}</span>
        </div>
        <div className="kv">
          <span className="k">class</span>
          <span className="v mono">{source.className}</span>
        </div>
        <div className="kv">
          <span className="k">file</span>
          <span className="v mono">{source.fileName}</span>
        </div>
        <div className="kv">
          <span className="k">program</span>
          <span className="v mono">{programName}</span>
        </div>
      </div>
      <div className="inline-actions">
        <button
          className="btn btn-accent"
          onClick={() => downloadText(source.fileName, source.source, 'text/x-java-source')}
        >
          下载 {source.fileName}
        </button>
        <button
          className="btn"
          onClick={async () => {
            const ok = await copyText(source.source);
            setCopied(ok);
            store.setNoticeText(ok ? 'success' : 'warning', ok ? '已复制 Java 源码' : '复制失败');
          }}
        >
          {copied ? '已复制 ✓' : '复制源码'}
        </button>
        <span className="grow" />
        <span className="muted small">
          {source.source.split('\n').length} 行 · 参数已冻结，不生成热改通道
        </span>
      </div>
      <pre className="code-view">{source.source}</pre>
      <div className="note">
        真机/离线均由 <code>program.export</code> 或与 JavaPrinter 同规则的本地镜像生成；真机响应类型为{' '}
        <code>program.java</code>。
      </div>
    </Modal>
  );
}

function JavaExportForm({ onClose }: { onClose: () => void }) {
  const store = useStudioStore();
  const state = useStudio();
  const [packageName, setPackageName] = useState(DEFAULT_PACKAGE);
  const [className, setClassName] = useState(suggestClassName(state.program));
  const [busy, setBusy] = useState(false);
  const source = state.javaSource;

  if (source) {
    return <JavaExportDialog source={source} programName={state.program.name} onClose={onClose} />;
  }

  return (
    <Modal title="导出 Java" onClose={onClose}>
      <div className="form-grid">
        <label className="field-row wide">
          <span>packageName</span>
          <input
            className="input mono"
            value={packageName}
            onChange={(event) => setPackageName(event.target.value)}
            placeholder={DEFAULT_PACKAGE}
          />
        </label>
        <label className="field-row wide">
          <span>className</span>
          <input
            className="input mono"
            value={className}
            onChange={(event) => setClassName(event.target.value)}
            placeholder={suggestClassName(state.program)}
          />
        </label>
      </div>
      <div className="note">
        参数在导出时冻结为常量，不生成热改通道。真机调用 <code>program.export</code>，返回{' '}
        <code>program.java</code>（packageName / className / fileName / source）。
      </div>
      {state.validation.errors.length > 0 && (
        <div className="note error">校验未通过：{state.validation.errors.length} 个错误，请先修复。</div>
      )}
      <div className="inline-actions">
        <button
          className="btn btn-accent"
          disabled={busy || state.status !== 'online'}
          onClick={async () => {
            setBusy(true);
            try {
              await store.exportJava(packageName, className);
            } finally {
              setBusy(false);
            }
          }}
        >
          {busy ? '导出中…' : '生成 Java'}
        </button>
        <button className="btn btn-ghost" onClick={onClose}>
          取消
        </button>
      </div>
    </Modal>
  );
}

// ------------------------------------------------------------------ toolbar

function ConnectionControls() {
  const store = useStudioStore();
  const state = useStudio();
  const [kind, setKind] = useState(state.transportKind);
  const [url, setUrl] = useState(state.robotUrl);
  useEffect(() => setUrl(state.robotUrl), [state.robotUrl]);
  const connecting = state.status === 'connecting';
  const online = state.status === 'online';

  return (
    <div className="toolbar-group">
      <div className="toolbar-label">连接</div>
      <select
        className="input input-compact"
        value={kind}
        title="数据通道（切换不影响当前编辑的 IR）"
        onChange={(event) => setKind(event.target.value as typeof kind)}
      >
        <option value="mock">Mock（离线）</option>
        <option value="robot">机器人 8081</option>
      </select>
      {kind === 'robot' ? (
        <input
          className="input input-compact ws-input"
          value={url}
          onChange={(event) => setUrl(event.target.value)}
          placeholder="ws://robot-ip:8081"
          title="机器人 8081 WebSocket 地址；也可用 ?ws=ip:port"
        />
      ) : (
        <span className="muted small">localStorage 持久化</span>
      )}
      <button
        className="btn btn-small"
        disabled={connecting}
        onClick={() => {
          if (kind === 'mock') void store.connectMock();
          else void store.connectRobot(url);
        }}
      >
        {connecting ? '连接中…' : online ? '重连' : '连接'}
      </button>
      <button className="btn btn-ghost btn-small" disabled={state.status === 'disconnected'} onClick={() => store.disconnect()}>
        断开
      </button>
      <Badge tone={online ? 'ok' : state.status === 'connecting' ? 'warn' : 'muted'}>
        {statusLabel(state.status)}
      </Badge>
    </div>
  );
}

function ProgramControls({
  onJava,
  onLoad,
  onImport,
  javaBusy,
}: {
  onJava: () => void;
  onLoad: (name: string) => void;
  onImport: (file: File) => void;
  javaBusy: boolean;
}) {
  const store = useStudioStore();
  const state = useStudio();
  const online = state.status === 'online';
  const fileRef = useRef<HTMLInputElement>(null);
  const [menu, setMenu] = useState(false);

  return (
    <div className="toolbar-group program-group">
      <div className="toolbar-label">程序</div>
      <input
        className="input input-compact program-name-input"
        value={state.program.name}
        title="程序名（保存时使用；改名后 Save 即另存为新名称）"
        onChange={(event) => store.setProgramName(event.target.value)}
        onBlur={() => {
          if (!state.program.name.trim()) store.setError('程序名不能为空');
        }}
      />
      {state.dirty && <span className="dirty-dot" title="有未保存更改" />}
      <button className="btn btn-accent btn-small" disabled={!online || !!state.busy} onClick={() => void store.saveProgram()}>
        {state.busy?.includes('保持') || state.busy?.includes('保存') ? '保存中…' : '保存'}
      </button>
      <button
        className="btn btn-small"
        disabled={!online || !!state.busy}
        onClick={() => {
          const name = window.prompt('另存为新的程序名', `${state.program.name}-copy`);
          if (name && name.trim()) void store.saveAsProgram(name.trim(), true);
        }}
      >
        另存为
      </button>
      <button className="btn btn-ghost btn-small" disabled={!online} onClick={() => setMenu((v) => !v)}>
        程序列表 ▾
      </button>
      {menu && (
        <div className="program-menu">
          <div className="program-menu-head">
            <span>机器人/本地程序</span>
            <button className="btn btn-ghost btn-small" onClick={() => setMenu(false)}>
              ✕
            </button>
          </div>
          {state.programs.length === 0 && <div className="muted small pad">还没有保存的程序。</div>}
          {state.programs.map((name) => (
            <div className={`program-menu-row ${name === state.activeName ? 'active' : ''}`} key={name}>
              <button
                className="program-menu-load"
                onClick={() => {
                  setMenu(false);
                  if (!state.dirty || window.confirm('当前程序有未保存更改，仍要加载其它程序吗？')) onLoad(name);
                }}
              >
                <span className="mono">{name}</span>
                {name === state.activeName && <Badge tone="accent">当前</Badge>}
              </button>
              <button
                className="btn btn-ghost btn-small"
                disabled={!online}
                title="重命名（另存为新名称并删除旧名称）"
                onClick={() => {
                  const next = window.prompt('新的程序名', name);
                  if (!next || !next.trim() || next.trim() === name) return;
                  void (async () => {
                    // The backend has no rename call: load the selected program
                    // (the current draft must not be silently replaced), save it
                    // under the new name, then delete the old entry.
                    if (name !== state.activeName || state.program.name !== name) {
                      if (state.dirty && !window.confirm('当前程序有未保存更改，重命名其它程序需要先加载它。继续吗？')) return;
                      if (!(await store.loadProgram(name))) return;
                    }
                    const ok = await store.saveAsProgram(next.trim(), true);
                    if (ok) await store.deleteProgram(name);
                  })();
                }}
              >
                重命名
              </button>
              <button
                className="btn btn-ghost btn-small danger"
                disabled={!online}
                onClick={() => {
                  if (window.confirm(`删除程序 ${name}？`)) void store.deleteProgram(name);
                }}
              >
                删除
              </button>
            </div>
          ))}
        </div>
      )}
      <button
        className="btn btn-small"
        onClick={() => {
          if (!state.dirty || window.confirm('当前程序有未保存更改，仍要新建吗？')) {
            const name = window.prompt('新程序名', 'untitled');
            if (name && name.trim()) store.newProgram(name.trim());
          }
        }}
      >
        新建
      </button>
      <button
        className="btn btn-ghost btn-small"
        onClick={() => {
          if (!state.dirty || window.confirm('当前程序有未保存更改，仍要导入吗？')) fileRef.current?.click();
        }}
      >
        导入
      </button>
      <input
        ref={fileRef}
        type="file"
        accept=".json,.autoprogram.json,application/json"
        style={{ display: 'none' }}
        onChange={async (event) => {
          const file = event.target.files?.[0];
          event.target.value = '';
          if (file) onImport(file);
        }}
      />
      <button
        className="btn btn-ghost btn-small"
        title="导出 .autoprogram.json（IR）"
        onClick={() => {
          if (state.validation.errors.length > 0) {
            if (!window.confirm(`当前程序有 ${state.validation.errors.length} 个校验错误，仍要导出吗？`)) return;
          }
          downloadText(
            `${safeFileName(state.program.name || 'program')}.autoprogram.json`,
            JSON.stringify(state.program, null, 2),
            'application/json',
          );
        }}
      >
        导出 JSON
      </button>
      <button className="btn btn-small" disabled={!online || javaBusy || !!state.busy} onClick={onJava}>
        导出 Java
      </button>
    </div>
  );
}

function RunControls() {
  const store = useStudioStore();
  const state = useStudio();
  const online = state.status === 'online';
  const running = state.runner?.state === 'RUNNING';
  return (
    <div className="toolbar-group">
      <div className="toolbar-label">运行</div>
      <button
        className="btn btn-accent btn-small"
        disabled={!online || !state.hostActive || !!state.busy}
        title={state.hostActive ? '运行当前编辑的程序（program.run）' : '没有 AutoHost OpMode 运行'}
        onClick={() => {
          if (state.validation.errors.length > 0) {
            store.setError(`校验失败：${state.validation.errors.length} 个错误，无法运行`);
            return;
          }
          if (state.dirty) {
            if (!window.confirm('当前程序有未保存更改，仍要运行当前草稿吗？')) return;
          }
          void store.runProgram();
        }}
      >
        ▶ 运行
      </button>
      <button className="btn btn-small" disabled={!online || !!state.busy} onClick={() => void store.stopProgram()}>
        ■ 停止
      </button>
      <Badge tone={running ? 'ok' : state.runner?.state === 'ERROR' ? 'danger' : 'muted'}>
        {state.runner?.state ?? '无运行状态'}
      </Badge>
      {state.runner?.node && <span className="muted small mono">node {state.runner.node}</span>}
      <Badge tone={state.hostActive ? 'ok' : 'warn'}>
        {state.hostActive ? 'AutoHost 活跃' : '无 AutoHost'}
      </Badge>
    </div>
  );
}

// --------------------------------------------------------------------- app

export function App() {
  const store = useStudioStore();
  const state = useStudio();
  const [view, setView] = useState<MainView>('program');
  const [javaOpen, setJavaOpen] = useState(false);
  const [javaBusy] = useState(false);

  useEffect(() => {
    const handler = (event: BeforeUnloadEvent) => {
      if (!state.dirty) return;
      event.preventDefault();
      event.returnValue = '';
    };
    window.addEventListener('beforeunload', handler);
    return () => window.removeEventListener('beforeunload', handler);
  }, [state.dirty]);

  useEffect(() => {
    const handler = (event: KeyboardEvent) => {
      if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 's') {
        event.preventDefault();
        if (state.status === 'online' && !state.busy) void store.saveProgram();
      }
    };
    window.addEventListener('keydown', handler);
    return () => window.removeEventListener('keydown', handler);
  }, [state.status, state.busy, store]);

  useEffect(() => {
    const show = () => setView('program');
    window.addEventListener('auto-studio:show-program', show);
    return () => window.removeEventListener('auto-studio:show-program', show);
  }, []);

  const programs = useMemo(() => state.programs, [state.programs]);
  const activeName = state.activeName;
  const online = state.status === 'online';

  return (
    <div className="app">
      <header className="app-header">
        <div className="brand">
          <div className="brand-mark">A</div>
          <div>
            <div className="brand-title">Auto Studio</div>
            <div className="brand-sub">
              Team 19725 · AutoProgram v1 {state.robotName && `· ${state.robotName}`}
            </div>
          </div>
        </div>
        <div className="header-stats">
          <Badge tone={online ? 'ok' : 'muted'}>
            {online ? (state.transportKind === 'mock' ? 'Mock 离线模式' : '机器人已连接') : statusLabel(state.status)}
          </Badge>
          {state.busy && (
            <Badge tone="accent" pulse>
              {state.busy}
            </Badge>
          )}
          <Badge tone={state.validation.errors.length === 0 ? 'ok' : 'danger'}>
            {state.validation.errors.length === 0 ? '校验通过' : `${state.validation.errors.length} 个校验错误`}
          </Badge>
          {state.validation.warnings.length > 0 && (
            <Badge tone="warn">{state.validation.warnings.length} 个警告</Badge>
          )}
        </div>
      </header>

      <div className="toolbar">
        <ConnectionControls />
        <ProgramControls
          javaBusy={javaBusy}
          onJava={() => {
            store.clearJavaSource();
            setJavaOpen(true);
          }}
          onLoad={(name) => void store.loadProgram(name)}
          onImport={async (file) => {
            const text = await readFileText(file);
            store.importProgramText(text);
          }}
        />
        <RunControls />
      </div>

      {(state.error || state.notice) && (
        <div className="message-bar">
          {state.error && (
            <div className="message error">
              <span className="message-icon">!</span>
              <span className="grow">{state.error}</span>
              <button className="btn btn-ghost btn-small" onClick={() => store.setError(null)}>
                关闭
              </button>
            </div>
          )}
          {state.notice && (
            <div className={`message ${state.notice.kind}`}>
              <span className="message-icon">
                {state.notice.kind === 'success' ? '✓' : state.notice.kind === 'warning' ? '!' : 'i'}
              </span>
              <span className="grow">{state.notice.text}</span>
              <button
                className="btn btn-ghost btn-small"
                onClick={() => store.setNoticeText('info', '')}
              >
                关闭
              </button>
            </div>
          )}
        </div>
      )}

      {online && !state.hostActive && (
        <div className="banner warn-banner">
          机器人上没有 AutoHost OpMode（<code>Auto Studio</code>）运行：程序运行/参数热调/选点记录不可用。
          可切到“机器人控制”在 8000 通道启动 <code>Auto Studio</code>。
        </div>
      )}
      {!online && state.status !== 'connecting' && (
        <div className="banner offline-banner">
          离线/只读：可以继续编辑当前程序草稿，但保存、运行、导出 Java 与热调需要连接。
        </div>
      )}

      <nav className="main-tabs">
        {VIEWS.map(([key, label, sub]) => (
          <button
            key={key}
            className={`main-tab ${view === key ? 'active' : ''}`}
            onClick={() => setView(key)}
            title={sub}
          >
            <span>{label}</span>
            <span className="main-tab-sub">{sub}</span>
          </button>
        ))}
        <div className="grow" />
        <div className="program-summary">
          <span className="mono">{state.program.name || '（未命名）'}</span>
          {activeName && <span className="muted">· 已保存为 {activeName}</span>}
          <span className="muted">
            · {state.program.nodes.length} 节点 · {state.program.edges.length} 边 ·{' '}
            {Object.keys(state.program.paths).length} 路径
          </span>
        </div>
      </nav>

      <main className={`workspace view-${view}`}>
        {view === 'program' && (
          <>
            <aside className="workspace-left">
              <ActionPalette />
            </aside>
            <section className="workspace-center">
              <ProgramEditor />
            </section>
            <aside className="workspace-right">
              <Inspector />
            </aside>
          </>
        )}
        {view === 'timeline' && (
          <>
            <aside className="workspace-left compact">
              <ActionPalette />
            </aside>
            <section className="workspace-center">
              <Timeline />
            </section>
            <aside className="workspace-right">
              <Inspector />
            </aside>
          </>
        )}
        {view === 'visualizer' && (
          <>
            <section className="workspace-center wide">
              <VisualizerView />
            </section>
            <aside className="workspace-right">
              <Inspector />
            </aside>
          </>
        )}
        {view === 'dashboard' && (
          <section className="workspace-center wide">
            <DashboardPanel />
          </section>
        )}
      </main>

      {javaOpen && <JavaExportForm onClose={() => setJavaOpen(false)} />}
      <footer className="app-footer">
        <span>
          程序草稿 <span className="mono">{state.program.name || '（未命名）'}</span>
          {state.dirty ? ' · 有未保存更改' : ' · 已保存'}
        </span>
        <span className="muted">
          数据通道 {state.transportKind === 'mock' ? 'Mock' : 'Robot 8081'} · 控制通道 8000 · 编辑 {' '}
          {programs.length} 个已保存程序
        </span>
      </footer>
    </div>
  );
}

export default App;
