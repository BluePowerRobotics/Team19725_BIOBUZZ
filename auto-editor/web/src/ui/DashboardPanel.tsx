import { useEffect, useMemo, useState, useSyncExternalStore } from 'react';
import {
  BUILTIN_OPMODES,
  coerceConfigValue,
  flattenConfig,
  type ConfigLeaf,
} from '../dashboard/protocol';
import { DashboardStore, defaultDashboardUrl, type DashboardState } from '../dashboard/DashboardStore';
import { Badge, DraftText, Empty, Panel, Toggle } from './controls';

const STICK_FIELDS = [
  ['left_stick_x', '左 X'],
  ['left_stick_y', '左 Y'],
  ['right_stick_x', '右 X'],
  ['right_stick_y', '右 Y'],
  ['left_trigger', '左扳机'],
  ['right_trigger', '右扳机'],
] as const;

const BUTTON_FIELDS = [
  ['a', 'A'],
  ['b', 'B'],
  ['x', 'X'],
  ['y', 'Y'],
  ['left_bumper', 'LB'],
  ['right_bumper', 'RB'],
  ['dpad_up', '↑'],
  ['dpad_down', '↓'],
  ['dpad_left', '←'],
  ['dpad_right', '→'],
  ['start', 'START'],
  ['back', 'BACK'],
  ['guide', 'GUIDE'],
  ['left_stick_button', 'L3'],
  ['right_stick_button', 'R3'],
  ['touchpad', '触摸板'],
] as const;

function GamepadPad({
  store,
  which,
  pad,
  enabled,
}: {
  store: DashboardStore;
  which: 1 | 2;
  pad: DashboardState['gamepad1'];
  enabled: boolean;
}) {
  return (
    <div className="pad">
      <div className="pad-head">
        <span>gamepad{which}</span>
        <span className="muted">100–150ms 持续发送</span>
      </div>
      <div className="pad-sticks">
        {STICK_FIELDS.map(([field, label]) => (
          <label className="pad-axis" key={field}>
            <span>{label}</span>
            <input
              type="range"
              min={field.includes('trigger') ? 0 : -1}
              max={1}
              step={0.05}
              value={pad[field]}
              disabled={!enabled}
              onChange={(event) => store.setGamepad(which, { [field]: Number(event.target.value) })}
              onDoubleClick={() => store.setGamepad(which, { [field]: 0 })}
            />
            <span className="mono pad-value">{pad[field].toFixed(2)}</span>
          </label>
        ))}
      </div>
      <div className="pad-buttons">
        {BUTTON_FIELDS.map(([field, label]) => (
          <button
            key={field}
            className={`pad-btn ${pad[field] ? 'on' : ''}`}
            disabled={!enabled}
            title={field}
            onPointerDown={(event) => {
              event.currentTarget.setPointerCapture(event.pointerId);
              store.setGamepad(which, { [field]: true });
            }}
            onPointerUp={() => store.setGamepad(which, { [field]: false })}
            onPointerCancel={() => store.setGamepad(which, { [field]: false })}
            onLostPointerCapture={() => store.setGamepad(which, { [field]: false })}
          >
            {label}
          </button>
        ))}
      </div>
    </div>
  );
}

function ConfigEditor({ store, state }: { store: DashboardStore; state: DashboardState }) {
  const leaves: ConfigLeaf[] = useMemo(() => flattenConfig(state.configRoot), [state.configRoot]);
  const [drafts, setDrafts] = useState<Record<string, string>>({});

  useEffect(() => {
    setDrafts({});
  }, [state.configRoot]);

  const currentValue = (leaf: ConfigLeaf): unknown => {
    const diff = state.configDiff[leaf.key];
    return diff ? diff.value : leaf.variable.value;
  };

  const commit = (leaf: ConfigLeaf, raw: string | boolean) => {
    let value: unknown;
    try {
      value = coerceConfigValue(leaf.variable, raw);
    } catch (error) {
      store.setConfigValue(leaf.key, raw);
      return;
    }
    store.setConfigValue(leaf.key, value as string | boolean);
    setDrafts((prev) => ({ ...prev, [leaf.key]: String(raw) }));
  };

  return (
    <div className="config-editor">
      <div className="section-head">
        <div className="section-title">@Config 全局标定（{leaves.length}）</div>
        <div className="row">
          <button className="btn btn-small" onClick={() => store.refreshConfig()} disabled={state.status !== 'connected'}>
            读取
          </button>
          <button
            className="btn btn-small"
            onClick={() => {
              setDrafts({});
              store.discardConfig();
            }}
            disabled={Object.keys(state.configDiff).length === 0}
          >
            放弃修改
          </button>
          <button
            className="btn btn-accent btn-small"
            onClick={() => store.saveConfig()}
            disabled={state.status !== 'connected' || Object.keys(state.configDiff).length === 0}
          >
            保存配置
          </button>
        </div>
      </div>
      {state.configError && <div className="note warn">{state.configError}</div>}
      {leaves.length === 0 && (
        <Empty>
          {state.status === 'connected'
            ? '没有读到 @Config 变量（GET_CONFIG / RECEIVE_CONFIG）。'
            : '先连接 8000 Dashboard 控制通道。'}
        </Empty>
      )}
      {leaves.map((leaf) => {
        const value = currentValue(leaf);
        const type = leaf.variable.type;
        const isBool = type === 'boolean' || type === 'bool';
        const isEnum = type === 'enum' && Array.isArray(leaf.variable.enumValues) && leaf.variable.enumValues.length > 0;
        const draft = drafts[leaf.key] ?? String(value ?? '');
        const changed = leaf.key in state.configDiff;
        return (
          <div className={`config-row ${changed ? 'changed' : ''}`} key={leaf.key}>
            <div className="config-label" title={leaf.key}>
              <span className="mono">{leaf.label}</span>
              <Badge tone="muted">{type}</Badge>
              {changed && <Badge tone="warn">已修改</Badge>}
            </div>
            <div className="config-input">
              {isBool ? (
                <input
                  type="checkbox"
                  checked={Boolean(value)}
                  onChange={(event) => commit(leaf, event.target.checked)}
                />
              ) : isEnum ? (
                <select
                  className="input input-compact"
                  value={String(value ?? '')}
                  onChange={(event) => commit(leaf, event.target.value)}
                >
                  {leaf.variable.enumValues!.map((option) => (
                    <option key={option} value={option}>
                      {option}
                    </option>
                  ))}
                </select>
              ) : (
                <DraftText
                  value={draft}
                  mono
                  key={`${leaf.key}:${String(value)}`}
                  onCommit={(next) => {
                    if (next === String(value)) return;
                    commit(leaf, next);
                  }}
                />
              )}
            </div>
          </div>
        );
      })}
    </div>
  );
}

function OpModeCard({ store, state }: { store: DashboardStore; state: DashboardState }) {
  const [selected, setSelected] = useState('Auto Studio');
  const opModes = state.opModes.length > 0 ? state.opModes : BUILTIN_OPMODES;
  const connected = state.status === 'connected';
  const active = state.robotStatus?.activeOpMode ?? '';
  return (
    <div className="opmode-card">
      <div className="section-title">OpMode 控制（8000 Dashboard）</div>
      <div className="opmode-list">
        {opModes.map((mode) => {
          const isActive = active === mode.name;
          const isSelected = selected === mode.name;
          return (
            <button
              key={mode.name}
              className={`opmode-row ${isSelected ? 'selected' : ''} ${isActive ? 'active' : ''}`}
              onClick={() => setSelected(mode.name)}
            >
              <span className="opmode-dot" />
              <span className="opmode-name">{mode.name}</span>
              <Badge tone="muted">{mode.group ?? 'default'}</Badge>
              {isActive && <Badge tone="ok">运行中</Badge>}
            </button>
          );
        })}
      </div>
      <div className="inline-actions">
        <button
          className="btn btn-small"
          disabled={!connected}
          onClick={() => store.initOpMode(selected)}
        >
          INIT {selected}
        </button>
        <button className="btn btn-accent btn-small" disabled={!connected} onClick={() => store.startOpMode()}>
          START
        </button>
        <button className="btn btn-small danger" disabled={!connected} onClick={() => store.stopOpMode()}>
          STOP
        </button>
        <button className="btn btn-ghost btn-small" disabled={!connected} onClick={() => store.refreshStatus()}>
          刷新状态
        </button>
      </div>
      <div className="note">
        依次 INIT → START 启动所选 OpMode（无需 Driver Station）。“Auto Studio” 是程序运行宿主；“Auto Studio
        Pick Pose” 负责手柄选点（需本页面保持在线）；“Auto Studio Gamepad Test” 用于验证虚拟手柄。
      </div>
      {state.robotStatus && (
        <div className="kv-grid">
          <div className="kv">
            <span className="k">enabled</span>
            <span className="v mono">{String(state.robotStatus.enabled)}</span>
          </div>
          <div className="kv">
            <span className="k">activeOpMode</span>
            <span className="v mono">{state.robotStatus.activeOpMode ?? '—'}</span>
          </div>
          <div className="kv">
            <span className="k">status</span>
            <span className="v mono">{state.robotStatus.activeOpModeStatus ?? '—'}</span>
          </div>
          <div className="kv">
            <span className="k">battery</span>
            <span className="v mono">{state.robotStatus.batteryVoltage ?? '—'} V</span>
          </div>
          {state.robotStatus.errorMessage && (
            <div className="kv">
              <span className="k">error</span>
              <span className="v error-text">{state.robotStatus.errorMessage}</span>
            </div>
          )}
          {state.robotStatus.warningMessage && (
            <div className="kv">
              <span className="k">warning</span>
              <span className="v warn-text">{state.robotStatus.warningMessage}</span>
            </div>
          )}
        </div>
      )}
    </div>
  );
}

export function DashboardPanel() {
  const [store] = useState(() => new DashboardStore({ url: defaultDashboardUrl() }));
  const [url, setUrl] = useState(store.getSnapshot().url);
  const state = useSyncExternalStore(store.subscribe, store.getSnapshot, store.getSnapshot);

  useEffect(() => () => store.dispose(), [store]);

  const connected = state.status === 'connected';
  return (
    <div className="dashboard-view">
      <Panel
        title="8000 控制通道（FtcDashboard 协议）"
        subtitle="启动/停止 OpMode · 虚拟手柄 · @Config 标定"
        actions={
          <div className="row">
            <Badge tone={connected ? 'ok' : state.status === 'connecting' ? 'warn' : 'muted'}>
              {connected ? '已连接' : state.status === 'connecting' ? '连接中…' : '未连接'}
            </Badge>
            <Badge tone="muted">{state.url}</Badge>
          </div>
        }
      >
        <div className="toolbar-line">
          <input
            className="input grow"
            value={url}
            onChange={(event) => setUrl(event.target.value)}
            placeholder="ws://robot-ip:8000"
            title="FtcDashboard 8000 WebSocket 地址"
          />
          <button
            className="btn"
            onClick={() => {
              store.setUrl(url);
              store.connect(url);
            }}
          >
            连接 8000
          </button>
          <button className="btn btn-ghost" onClick={() => store.disconnect()} disabled={state.status === 'disconnected'}>
            断开
          </button>
        </div>
        {state.error && <div className="note error">{state.error}</div>}
        {state.lastMessageAt && (
          <div className="muted small">最近消息：{new Date(state.lastMessageAt).toLocaleTimeString()}（每 1s GET_ROBOT_STATUS）</div>
        )}
        <OpModeCard store={store} state={state} />
      </Panel>

      <Panel
        title="虚拟手柄注入"
        subtitle="每 120ms 发送完整 gamepad1/gamepad2；停止后约 500ms 机器人自动清零"
        actions={
          <div className="row">
            <Toggle
              checked={state.gamepadEnabled}
              onChange={(value) => {
                if (value) store.enableGamepad();
                else store.disableGamepad();
              }}
              label={state.gamepadEnabled ? '正在发送' : '停止发送'}
              disabled={!connected}
            />
            <button
              className="btn btn-small"
              disabled={!connected}
              onClick={() => store.resetGamepad()}
            >
              清零
            </button>
          </div>
        }
      >
        {!connected && <div className="note warn">连接 8000 后才能注入手柄；停止发送约 500ms 后机器人清零。</div>}
        <div className="pads-grid">
          <GamepadPad store={store} which={1} pad={state.gamepad1} enabled={connected && state.gamepadEnabled} />
          <GamepadPad store={store} which={2} pad={state.gamepad2} enabled={connected && state.gamepadEnabled} />
        </div>
        <div className="note">
          按钮按住为 true、松开即 false；摇杆/扳机双击数值归零。打开“正在发送”后，Dashboard 0.5.1
          的 LinearOpMode 看门狗会保持 OpMode 存活；关闭发送约 500ms 后手柄自动归零。
        </div>
      </Panel>

      <Panel title="@Config 全局标定" subtitle="GET_CONFIG / SAVE_CONFIG（configDiff）">
        <ConfigEditor store={store} state={state} />
      </Panel>
    </div>
  );
}
