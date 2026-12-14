/**
 * 顶栏右半部分（程序名 / 队伍 / 文件操作 / 验证 / 模式切换）。
 *
 * 为什么自己在组件内部建一条传输：
 * `program.exportJava` / `program.save` 是「请求—响应」语义，而运行态的
 * `useRuntimeLink`（web-views 负责）刻意只处理遥测/标定、不碰程序文件类消息。
 * 这里建一个**短命**的独立通道（挂载时 connect，卸载时 close），只用来收发这几条消息，
 * 避免和运行态通道抢同一份状态，也不影响 `store` 的任何公共 API。
 */

import {
  useCallback,
  useEffect,
  useMemo,
  useRef,
  useState,
  type ChangeEvent,
  type ReactElement,
} from 'react';
import {
  AUTONOMOUS_DURATION_MS,
  IR_VERSION,
  cloneProgram,
  coerceProgram,
  isProgramValid,
  robotLaneNominalMs,
  validateProgram,
} from '../model/ir';
import type { AutoProgram, Issue } from '../model/ir';
import { PRESETS, findPreset } from '../presets';
import { blankProgram, useEditor, type EditorMode } from '../store/editor';
import { createTransport } from '../transport';
import type { ClientMessage, ServerMessage, Transport, TransportKind } from '../transport';
import { fmtMs } from './shared/format';
import './Toolbar.css';

/** 模式按钮 */
const MODES: { id: EditorMode; label: string; hint: string }[] = [
  { id: 'edit', label: '编辑', hint: '拖节点、改参数、连边' },
  { id: 'run', label: '运行', hint: '连机器人、看遥测、回放 trace' },
  { id: 'calib', label: '标定', hint: '标队友位姿 / 采轨迹' },
];

/** 请求超时（mock 握手 200ms，留足余量） */
const REQUEST_TIMEOUT_MS = 4000;

/** 一条「请求—响应」的等待句柄 */
interface Pending {
  pred: (msg: ServerMessage) => boolean;
  resolve: (msg: ServerMessage) => void;
  reject: (err: Error) => void;
  timer: number;
}

/** 等通道变成 open（`onStatus` 会先回调当前状态） */
function waitOpen(t: Transport, timeoutMs = REQUEST_TIMEOUT_MS): Promise<void> {
  if (t.status === 'open') return Promise.resolve();
  return new Promise<void>((resolve, reject) => {
    let settled = false;
    const timer = window.setTimeout(() => {
      if (settled) return;
      settled = true;
      off();
      reject(new Error('连接超时（通道未就绪）'));
    }, timeoutMs);
    const off = t.onStatus((s) => {
      if (settled) return;
      if (s === 'open') {
        settled = true;
        off();
        window.clearTimeout(timer);
        resolve();
      } else if (s === 'closed') {
        settled = true;
        off();
        window.clearTimeout(timer);
        reject(new Error('通道已关闭'));
      }
    });
  });
}

/** 编辑器侧的请求通道 */
function useEditorLink(kind: TransportKind): {
  exportJava(program: AutoProgram): Promise<string>;
  saveProgram(name: string, program: AutoProgram): Promise<void>;
  setMain(name: string): Promise<void>;
  runProgram(name: string): Promise<void>;
} {
  const transportRef = useRef<Transport | null>(null);
  const pendings = useRef<Pending[]>([]);

  useEffect(() => {
    const t = createTransport(kind);
    transportRef.current = t;

    const offMsg = t.onMessage((msg: ServerMessage) => {
      const list = pendings.current;
      for (let i = 0; i < list.length; i += 1) {
        const p = list[i];
        if (p === undefined || !p.pred(msg)) continue;
        list.splice(i, 1);
        window.clearTimeout(p.timer);
        p.resolve(msg);
        return;
      }
    });
    t.connect();

    return () => {
      offMsg();
      t.close();
      transportRef.current = null;
      const list = pendings.current;
      pendings.current = [];
      for (const p of list) {
        window.clearTimeout(p.timer);
        p.reject(new Error('通道已关闭'));
      }
    };
  }, [kind]);

  const ask = useCallback(
    (msg: ClientMessage, pred: (m: ServerMessage) => boolean): Promise<ServerMessage> => {
      return new Promise<ServerMessage>((resolve, reject) => {
        const t = transportRef.current;
        if (t === null) {
          reject(new Error('通道未建立'));
          return;
        }
        void waitOpen(t)
          .then(() => {
            const timer = window.setTimeout(() => {
              pendings.current = pendings.current.filter((p) => p.timer !== timer);
              reject(new Error(`等待回包超时：${msg.type}`));
            }, REQUEST_TIMEOUT_MS);
            pendings.current.push({ pred, resolve, reject, timer });
            t.send(msg);
          })
          .catch((err: unknown) => {
            reject(err instanceof Error ? err : new Error(String(err)));
          });
      });
    },
    [],
  );

  const exportJava = useCallback(
    async (program: AutoProgram): Promise<string> => {
      const msg = await ask({ type: 'program.exportJava', program }, (m) => m.type === 'program.java');
      if (msg.type !== 'program.java') throw new Error('回包类型不符');
      return msg.source;
    },
    [ask],
  );

  const saveProgram = useCallback(
    async (name: string, program: AutoProgram): Promise<void> => {
      const msg = await ask({ type: 'program.save', name, program }, (m) => m.type === 'program.saved' || m.type === 'error');
      if (msg.type === 'error') throw new Error(msg.message);
    },
    [ask],
  );

  /** 把已保存的程序设为主程序（开机自动加载的那份） */
  const setMain = useCallback(
    async (name: string): Promise<void> => {
      const msg = await ask({ type: 'program.setMain', name }, (m) => m.type === 'program.saved' || m.type === 'error');
      if (msg.type === 'error') throw new Error(msg.message);
    },
    [ask],
  );

  /** 热重启：让机器人立刻改跑这个程序（不需要重按 ▶） */
  const runProgram = useCallback(
    async (name: string): Promise<void> => {
      const msg = await ask({ type: 'program.run', name }, (m) => m.type === 'program.loaded' || m.type === 'error');
      if (msg.type === 'error') throw new Error(msg.message);
    },
    [ask],
  );

  return { exportJava, saveProgram, setMain, runProgram };
}

// ============================================================ 组件

export interface ToolbarProps {
  /** 额外的 CSS 类名 */
  className?: string;
}

export default function Toolbar({ className }: ToolbarProps): ReactElement {
  const {
    program,
    state,
    setProgram,
    setMode,
    markSaved,
    undo,
    redo,
    canUndo,
    canRedo,
    issues,
  } = useEditor();
  const { exportJava, saveProgram, setMain, runProgram } = useEditorLink(state.transportKind);

  // ---- 程序名草稿（避免每敲一个字符压一次 undo 栈）
  const [nameDraft, setNameDraft] = useState(program.name);
  const lastName = useRef(program.name);
  useEffect(() => {
    if (program.name !== lastName.current) {
      lastName.current = program.name;
      setNameDraft(program.name);
    }
  }, [program.name]);

  const commitName = useCallback((): void => {
    const next = nameDraft.trim();
    if (next === '' || next === program.name) {
      setNameDraft(program.name);
      return;
    }
    setProgram({ ...program, name: next });
  }, [nameDraft, program, setProgram]);

  // ---- 弹窗状态
  const [javaSource, setJavaSource] = useState<string | null>(null);
  const [javaError, setJavaError] = useState<string | null>(null);
  const [showIssues, setShowIssues] = useState(false);
  const [issuesSnapshot, setIssuesSnapshot] = useState<Issue[]>([]);
  const [toast, setToast] = useState<string | null>(null);

  const notify = useCallback((text: string): void => {
    setToast(text);
    window.setTimeout(() => {
      setToast((cur) => (cur === text ? null : cur));
    }, 2600);
  }, []);

  const fileRef = useRef<HTMLInputElement | null>(null);

  // ---- 新建
  const onNew = useCallback((): void => {
    if (!isProgramValid(program) || program.nodes.length > 0) {
      if (!window.confirm('新建会丢弃当前未导出的修改，继续？')) return;
    }
    setProgram(blankProgram(`Untitled-${program.teamColor}`));
    notify('已新建空程序');
  }, [program, setProgram, notify]);

  // ---- 载入预置（复现队伍已手写的自动程序）
  const onLoadPreset = useCallback(
    (id: string): void => {
      if (id === '') return;
      const entry = findPreset(id);
      if (entry === undefined) {
        notify(`预置 ${id} 不存在`);
        return;
      }
      if (program.nodes.length > 0) {
        if (!window.confirm(`载入「${entry.label}」会丢弃当前未导出的修改，继续？`)) return;
      }
      // cloneProgram 深拷贝：预置常量是模块级单例，不能让编辑器原地改它
      setProgram(cloneProgram(entry.program));
      notify(`已载入「${entry.label}」—— ${entry.desc}`);
    },
    [program, setProgram, notify],
  );

  // ---- 另存（写到服务端程序列表）
  const onSaveAs = useCallback((): void => {
    const suggested = `${program.name}-copy`;
    const name = window.prompt('另存为（程序名）', suggested);
    if (name === null) return;
    const clean = name.trim();
    if (clean === '') {
      notify('名字为空，已取消');
      return;
    }
    const next: AutoProgram = { ...program, name: clean };
    setProgram(next);
    void saveProgram(clean, next)
      .then(() => {
        markSaved(clean);
        notify(`已另存为 ${clean}`);
      })
      .catch((err: unknown) => {
        notify(`另存失败：${err instanceof Error ? err.message : String(err)}`);
      });
  }, [program, setProgram, saveProgram, markSaved, notify]);

  // ---- 设为主程序：先存盘，再让机器人下次开机/现在就读它
  const onSetMain = useCallback((): void => {
    const clean = program.name.trim();
    if (clean === '') {
      notify('程序名为空，先起个名字');
      return;
    }
    void saveProgram(clean, program)
      .then(() => setMain(clean))
      .then(() => {
        markSaved(clean);
        notify(`已设为主程序 ${clean}（开机自动加载）`);
      })
      .catch((err: unknown) => {
        notify(`设为主程序失败：${err instanceof Error ? err.message : String(err)}`);
      });
  }, [program, saveProgram, setMain, markSaved, notify]);

  // ---- 运行：热重启到当前程序（要求 OpMode 已经在跑）
  const onRun = useCallback((): void => {
    const clean = program.name.trim();
    if (clean === '') {
      notify('程序名为空，先起个名字');
      return;
    }
    void saveProgram(clean, program)
      .then(() => runProgram(clean))
      .then(() => {
        markSaved(clean);
        notify(`机器人已切到 ${clean}（热重启）`);
      })
      .catch((err: unknown) => {
        notify(`运行失败：${err instanceof Error ? err.message : String(err)}`);
      });
  }, [program, saveProgram, runProgram, markSaved, notify]);

  // ---- 导入 JSON
  const onImportFile = useCallback(
    (e: ChangeEvent<HTMLInputElement>): void => {
      const file = e.target.files?.[0];
      e.target.value = '';
      if (file === undefined) return;
      void file
        .text()
        .then((text) => {
          const raw: unknown = JSON.parse(text);
          const next = coerceProgram(raw);
          setProgram(next);
          notify(`已导入 ${next.name}（${next.nodes.length} 节点）`);
        })
        .catch((err: unknown) => {
          notify(`导入失败：${err instanceof Error ? err.message : String(err)}`);
        });
    },
    [setProgram, notify],
  );

  // ---- 导出 JSON
  const onExportJson = useCallback((): void => {
    const text = JSON.stringify(program, null, 2);
    const blob = new Blob([text], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `${program.name === '' ? 'auto' : program.name}.json`;
    a.click();
    URL.revokeObjectURL(url);
    notify('已导出 JSON');
  }, [program, notify]);

  // ---- 导出 Java
  const onExportJava = useCallback((): void => {
    setJavaError(null);
    void exportJava(program)
      .then((src) => {
        setJavaSource(src);
      })
      .catch((err: unknown) => {
        setJavaSource(null);
        setJavaError(err instanceof Error ? err.message : String(err));
      });
  }, [program, exportJava]);

  // ---- 验证
  const onValidate = useCallback((): void => {
    const snapshot = validateProgram(program, state.registry);
    setIssuesSnapshot(snapshot);
    setShowIssues(true);
  }, [program, state.registry]);

  const errorCount = useMemo(() => issues.filter((i) => i.level === 'error').length, [issues]);
  const warnCount = useMemo(() => issues.filter((i) => i.level === 'warning').length, [issues]);
  const usedMs = useMemo(() => robotLaneNominalMs(program), [program]);
  const over = usedMs > AUTONOMOUS_DURATION_MS;

  const importCount = useMemo(() => {
    const errs = issuesSnapshot.filter((i) => i.level === 'error').length;
    return { errs, total: issuesSnapshot.length };
  }, [issuesSnapshot]);

  return (
    <div className={`toolbar${className === undefined ? '' : ` ${className}`}`}>
      {/* 程序名 + 状态徽标 */}
      <div className="tb-name">
        <label className="sr-only" htmlFor="tb-program-name">
          程序名
        </label>
        <input
          id="tb-program-name"
          className="tb-name-input"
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
          <span className="faint mono tb-saved">{state.savedName}</span>
        ) : null}
      </div>

      {/* 队伍颜色 */}
      <div className="tb-seg" role="group" aria-label="队伍颜色">
        {(['RED', 'BLUE'] as const).map((c) => (
          <button
            key={c}
            type="button"
            className={program.teamColor === c ? 'is-active' : ''}
            title={c === 'RED' ? '红队视角' : '蓝队视角：队友禁区自动镜像'}
            onClick={() => {
              if (program.teamColor === c) return;
              setProgram({
                ...program,
                teamColor: c,
                allyZones: program.allyZones.map((z) => ({
                  ...z,
                  poly: z.poly.map(([x, y]) => [-x, -y] as [number, number]),
                })),
              });
            }}
          >
            {c}
          </button>
        ))}
      </div>

      <span className="topbar-sep" />

      {/* 撤销 / 重做 */}
      <div className="tb-group">
        <button type="button" className="tb-icon" title="撤销 (Ctrl+Z)" disabled={!canUndo} onClick={undo}>
          ↶
        </button>
        <button type="button" className="tb-icon" title="重做 (Ctrl+Shift+Z)" disabled={!canRedo} onClick={redo}>
          ↷
        </button>
      </div>

      <span className="topbar-sep" />

      {/* 文件操作 */}
      <div className="tb-group">
        <button type="button" className="tb-btn" title="新建空程序" onClick={onNew}>
          新建
        </button>
        <select
          className="tb-select"
          value=""
          title="载入队伍已手写的自动程序（翻译成 IR）"
          aria-label="载入预置"
          onChange={(e) => {
            onLoadPreset(e.target.value);
            e.target.value = '';
          }}
        >
          <option value="">载入预置…</option>
          {PRESETS.map((p) => (
            <option key={p.id} value={p.id} title={p.desc}>
              {p.label}
            </option>
          ))}
        </select>
        <button type="button" className="tb-btn" title="另存为新的程序名" onClick={onSaveAs}>
          另存
        </button>
        <button
          type="button"
          className="tb-btn"
          title="存盘并设为主程序 auto_program.json（机器人下次开机自动加载）"
          onClick={onSetMain}
        >
          设为主程序
        </button>
        <button
          type="button"
          className="tb-btn tb-btn--run"
          title="存盘并让正在跑的 OpMode 立刻改跑这个程序（需要已按 ▶ 开始）"
          onClick={onRun}
        >
          ▶ 运行
        </button>
        <button type="button" className="tb-btn" title="从 JSON 文件导入" onClick={() => fileRef.current?.click()}>
          导入 JSON
        </button>
        <button type="button" className="tb-btn" title="下载程序 JSON" onClick={onExportJson}>
          导出 JSON
        </button>
        <button type="button" className="tb-btn" title="生成 Java 源码" onClick={onExportJava}>
          导出 Java
        </button>
        <input
          ref={fileRef}
          type="file"
          accept=".json,application/json"
          className="tb-file"
          onChange={onImportFile}
        />
      </div>

      <span className="topbar-sep" />

      {/* 验证 */}
      <button
        type="button"
        className={`tb-btn tb-validate${errorCount > 0 ? ' is-error' : warnCount > 0 ? ' is-warn' : ' is-ok'}`}
        title="按 CONTRACT 规则校验当前程序"
        onClick={onValidate}
      >
        验证
        {errorCount > 0 ? <span className="tb-count">{errorCount}</span> : null}
        {errorCount === 0 && warnCount > 0 ? <span className="tb-count tb-count--warn">{warnCount}</span> : null}
      </button>

      <span className="topbar-spacer" />

      {/* 余量提示 */}
      <span className={`tb-budget mono${over ? ' is-over' : ''}`} title="robot 泳道名义时长 / 自动阶段上限">
        {fmtMs(usedMs)} / {AUTONOMOUS_DURATION_MS / 1000}s{over ? ' 超出' : ''}
      </span>

      {/* 模式切换 */}
      <div className="segmented" role="tablist" aria-label="模式">
        {MODES.map((m) => (
          <button
            key={m.id}
            type="button"
            role="tab"
            aria-selected={state.mode === m.id}
            title={m.hint}
            className={state.mode === m.id ? 'is-active' : ''}
            onClick={() => {
              setMode(m.id);
            }}
          >
            {m.label}
          </button>
        ))}
      </div>

      {toast !== null ? <div className="tb-toast">{toast}</div> : null}

      {/* ---------------- 弹窗：Java 源码 ---------------- */}
      {javaSource !== null || javaError !== null ? (
        <div
          className="tb-modal-backdrop"
          role="presentation"
          onClick={() => {
            setJavaSource(null);
            setJavaError(null);
          }}
        >
          <div className="tb-modal" role="dialog" aria-label="生成的 Java 源码" onClick={(e) => e.stopPropagation()}>
            <div className="tb-modal-head">
              <span className="tb-modal-title">
                {javaError !== null ? '导出 Java 失败' : '生成的 Java 源码（预览）'}
              </span>
              <button
                type="button"
                className="tb-icon"
                title="关闭"
                onClick={() => {
                  setJavaSource(null);
                  setJavaError(null);
                }}
              >
                ×
              </button>
            </div>
            {javaError !== null ? (
              <div className="tb-modal-error">{javaError}</div>
            ) : (
              <pre className="tb-java mono">{javaSource}</pre>
            )}
          </div>
        </div>
      ) : null}

      {/* ---------------- 弹窗：验证结果 ---------------- */}
      {showIssues ? (
        <div
          className="tb-modal-backdrop"
          role="presentation"
          onClick={() => {
            setShowIssues(false);
          }}
        >
          <div className="tb-modal" role="dialog" aria-label="校验结果" onClick={(e) => e.stopPropagation()}>
            <div className="tb-modal-head">
              <span className="tb-modal-title">
                校验结果 · {importCount.errs} 个错误 / {importCount.total} 条
              </span>
              <button
                type="button"
                className="tb-icon"
                title="关闭"
                onClick={() => {
                  setShowIssues(false);
                }}
              >
                ×
              </button>
            </div>
            {issuesSnapshot.length === 0 ? (
              <div className="tb-modal-ok">✓ 没有问题，可以导出</div>
            ) : (
              <ul className="tb-issue-list">
                {issuesSnapshot.map((i, k) => (
                  <li key={`${i.code}-${k}`} className={`tb-issue tb-issue--${i.level}`}>
                    <span className="tb-issue-level">{i.level === 'error' ? '错误' : '警告'}</span>
                    <span className="tb-issue-code mono">{i.code}</span>
                    <span className="tb-issue-msg">{i.message}</span>
                    {i.nodeId !== undefined ? <span className="tb-issue-node mono">{i.nodeId}</span> : null}
                  </li>
                ))}
              </ul>
            )}
          </div>
        </div>
      ) : null}
    </div>
  );
}

/** 供 App 复用的 IR 版本徽标文本 */
export const TOOLBAR_IR_LABEL = `IR v${IR_VERSION}`;
