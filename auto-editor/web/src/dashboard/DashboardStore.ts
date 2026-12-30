import {
  BUILTIN_OPMODES,
  coerceConfigValue,
  decodeDashboardFrame,
  emptyGamepad,
  encodeGamepadState,
  encodeGetConfig,
  encodeGetRobotStatus,
  encodeInitOpMode,
  encodeSaveConfig,
  encodeStartOpMode,
  encodeStopOpMode,
  flattenConfig,
  type ConfigVariable,
  type DashboardRobotStatus,
  type GamepadState,
  type OpModeInfo,
} from './protocol';

export type DashboardStatus = 'disconnected' | 'connecting' | 'connected';

export interface DashboardState {
  status: DashboardStatus;
  url: string;
  robotStatus: DashboardRobotStatus | null;
  opModes: OpModeInfo[];
  configRoot: unknown;
  configDiff: Record<string, ConfigVariable>;
  configError: string | null;
  gamepadEnabled: boolean;
  gamepad1: GamepadState;
  gamepad2: GamepadState;
  error: string | null;
  lastMessageAt: number | null;
}

export interface DashboardOptions {
  url?: string;
  autoReconnect?: boolean;
  pollMs?: number;
  gamepadMs?: number;
  WebSocketImpl?: typeof WebSocket;
}

/** `?ws=host:port` overrides only the Robot 8081 host; the dashboard shares the host on 8000. */
export function defaultDashboardUrl(
  search: string = typeof location !== 'undefined' ? location.search : '',
  hostname: string = typeof location !== 'undefined' ? location.hostname : '127.0.0.1',
): string {
  let host = hostname || '127.0.0.1';
  try {
    const param = new URLSearchParams(search).get('ws');
    if (param) {
      const parsed = new URL(param.includes('://') ? param : `ws://${param}`);
      if (parsed.hostname) host = parsed.hostname;
    }
  } catch {
    /* keep the page hostname */
  }
  const authority = host.startsWith('[') ? host : host.includes(':') ? `[${host}]` : host;
  return `ws://${authority}:8000`;
}

/**
 * Client for the FtcDashboard 8000 control channel. It deliberately knows
 * nothing about the Auto Editor IR: it only starts/stops OpModes, streams
 * gamepad state and edits @Config variables.
 */
export class DashboardStore {
  private state: DashboardState;
  private readonly listeners = new Set<() => void>();
  private socket: WebSocket | null = null;
  private manualClose = false;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private pollTimer: ReturnType<typeof setInterval> | null = null;
  private gamepadTimer: ReturnType<typeof setInterval> | null = null;
  private attempt = 0;
  private readonly autoReconnect: boolean;
  private readonly pollMs: number;
  private readonly gamepadMs: number;
  private readonly WebSocketImpl: typeof WebSocket;

  constructor(options: DashboardOptions = {}) {
    this.autoReconnect = options.autoReconnect ?? true;
    this.pollMs = options.pollMs ?? 1000;
    this.gamepadMs = options.gamepadMs ?? 120;
    this.WebSocketImpl = options.WebSocketImpl ?? WebSocket;
    this.state = {
      status: 'disconnected',
      url: options.url ?? defaultDashboardUrl(),
      robotStatus: null,
      opModes: BUILTIN_OPMODES.map((mode) => ({ ...mode })),
      configRoot: null,
      configDiff: {},
      configError: null,
      gamepadEnabled: false,
      gamepad1: emptyGamepad(),
      gamepad2: emptyGamepad(),
      error: null,
      lastMessageAt: null,
    };
  }

  getSnapshot = (): DashboardState => this.state;
  subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  private setState(patch: Partial<DashboardState>): void {
    this.state = { ...this.state, ...patch };
    for (const listener of [...this.listeners]) listener();
  }

  setUrl(url: string): void {
    this.setState({ url: url.trim() });
  }

  setSelectedOpMode(_name: string): void {
    /* selection lives in the panel; the store only needs the list */
  }

  connect(url?: string): void {
    const target = (url ?? this.state.url).trim();
    if (!target) {
      this.setState({ error: 'Dashboard 地址不能为空' });
      return;
    }
    this.manualClose = false;
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    this.closeSocket();
    this.setState({ url: target, status: 'connecting', error: null });
    let socket: WebSocket;
    try {
      socket = new this.WebSocketImpl(target);
    } catch (error) {
      this.setState({ status: 'disconnected', error: `连接 Dashboard 失败：${(error as Error).message}` });
      return;
    }
    this.socket = socket;
    socket.onopen = () => {
      if (this.socket !== socket) return;
      this.attempt = 0;
      this.setState({ status: 'connected', error: null });
      this.send(encodeGetRobotStatus());
      this.send(encodeGetConfig());
      this.startPolling();
      if (this.state.gamepadEnabled) this.startGamepadLoop();
    };
    socket.onmessage = (event) => {
      if (this.socket !== socket) return;
      this.handleMessage(event.data);
    };
    socket.onerror = () => {
      if (this.socket !== socket) return;
      this.setState({ error: 'Dashboard 连接错误（8000 端口可能未开启）' });
    };
    socket.onclose = () => {
      if (this.socket !== socket) return;
      this.socket = null;
      this.stopTimers();
      this.setState({ status: 'disconnected', gamepadEnabled: false });
      if (!this.manualClose && this.autoReconnect) this.scheduleReconnect();
    };
  }

  disconnect(): void {
    this.manualClose = true;
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
    this.closeSocket();
    this.setState({ status: 'disconnected', gamepadEnabled: false, error: null });
  }

  dispose(): void {
    this.disconnect();
    this.listeners.clear();
  }

  private closeSocket(): void {
    this.stopTimers();
    const socket = this.socket;
    this.socket = null;
    if (!socket) return;
    socket.onopen = null;
    socket.onmessage = null;
    socket.onerror = null;
    socket.onclose = null;
    try {
      socket.close();
    } catch {
      /* ignore */
    }
  }

  private scheduleReconnect(): void {
    if (this.reconnectTimer) return;
    const delay = Math.min(8000, 1000 * 2 ** Math.min(3, this.attempt++));
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      if (!this.manualClose) this.connect();
    }, delay);
  }

  private send(json: string): boolean {
    const socket = this.socket;
    if (!socket || socket.readyState !== 1) return false;
    try {
      socket.send(json);
      return true;
    } catch {
      return false;
    }
  }

  private startPolling(): void {
    if (this.pollTimer) return;
    this.pollTimer = setInterval(() => {
      this.send(encodeGetRobotStatus());
    }, this.pollMs);
  }

  private startGamepadLoop(): void {
    if (this.gamepadTimer) return;
    const tick = () => {
      this.send(encodeGamepadState(this.state.gamepad1, this.state.gamepad2));
    };
    tick();
    this.gamepadTimer = setInterval(tick, this.gamepadMs);
  }

  private stopGamepadLoop(): void {
    if (this.gamepadTimer) {
      clearInterval(this.gamepadTimer);
      this.gamepadTimer = null;
    }
  }

  private stopTimers(): void {
    this.stopGamepadLoop();
    if (this.pollTimer) {
      clearInterval(this.pollTimer);
      this.pollTimer = null;
    }
  }

  private handleMessage(data: unknown): void {
    const message = decodeDashboardFrame(data);
    if (!message) return;
    this.setState({ lastMessageAt: Date.now() });
    switch (message.type) {
      case 'RECEIVE_ROBOT_STATUS': {
        const status: DashboardRobotStatus = { ...message };
        delete (status as Record<string, unknown>).type;
        this.setState({ robotStatus: status });
        break;
      }
      case 'RECEIVE_OP_MODE_LIST': {
        const list = message.opModeInfoList;
        if (Array.isArray(list)) {
          const incoming: OpModeInfo[] = [];
          for (const item of list) {
            if (item && typeof item === 'object') {
              const name = (item as Record<string, unknown>).name;
              const group = (item as Record<string, unknown>).group;
              if (typeof name === 'string') incoming.push({ name, group: typeof group === 'string' ? group : undefined });
            }
          }
          if (incoming.length > 0) this.setState({ opModes: incoming });
        }
        break;
      }
      case 'RECEIVE_CONFIG': {
        let root: unknown = message.configRoot;
        if (typeof root === 'string') {
          try {
            root = JSON.parse(root);
          } catch {
            root = null;
          }
        }
        if (message.configRoot === undefined && message.variables !== undefined) root = message;
        this.setState({ configRoot: root, configDiff: {}, configError: null });
        break;
      }
      default:
        break;
    }
  }

  // ------------------------------------------------------------- OpModes

  initOpMode(name: string): boolean {
    const ok = this.send(encodeInitOpMode(name));
    if (ok) this.setState({ error: null });
    else this.setState({ error: 'Dashboard 未连接，无法初始化 OpMode' });
    return ok;
  }

  startOpMode(): boolean {
    const ok = this.send(encodeStartOpMode());
    if (ok) this.setState({ error: null });
    else this.setState({ error: 'Dashboard 未连接，无法启动 OpMode' });
    return ok;
  }

  stopOpMode(): boolean {
    const ok = this.send(encodeStopOpMode());
    if (ok) this.setState({ error: null });
    else this.setState({ error: 'Dashboard 未连接，无法停止 OpMode' });
    return ok;
  }

  refreshStatus(): void {
    if (!this.send(encodeGetRobotStatus())) this.setState({ error: 'Dashboard 未连接' });
  }

  // ---------------------------------------------------------------- config

  refreshConfig(): void {
    if (!this.send(encodeGetConfig())) this.setState({ error: 'Dashboard 未连接' });
  }

  configLeaves(): ReturnType<typeof flattenConfig> {
    return flattenConfig(this.state.configRoot);
  }

  setConfigValue(key: string, raw: string | boolean): boolean {
    const leaf = this.configLeaves().find((candidate) => candidate.key === key);
    if (!leaf) {
      this.setState({ configError: `未找到配置项 ${key}` });
      return false;
    }
    try {
      const value = coerceConfigValue(leaf.variable, raw);
      const variable: ConfigVariable = { ...leaf.variable, value };
      const configDiff = { ...this.state.configDiff };
      if (JSON.stringify(value) === JSON.stringify(leaf.variable.value)) delete configDiff[key];
      else configDiff[key] = variable;
      this.setState({ configDiff, configError: null });
      return true;
    } catch (error) {
      this.setState({ configError: `配置项 ${key}：${(error as Error).message}` });
      return false;
    }
  }

  saveConfig(): boolean {
    if (Object.keys(this.state.configDiff).length === 0) {
      this.setState({ configError: '没有修改过的配置项' });
      return false;
    }
    if (!this.send(encodeSaveConfig(this.state.configDiff))) {
      this.setState({ configError: 'Dashboard 未连接，无法保存配置' });
      return false;
    }
    this.setState({ configError: null });
    return true;
  }

  discardConfig(): void {
    this.setState({ configDiff: {}, configError: null });
  }

  // --------------------------------------------------------------- gamepad

  setGamepad(which: 1 | 2, patch: Partial<GamepadState>): void {
    const defined = Object.fromEntries(
      Object.entries(patch).filter(([, value]) => value !== undefined),
    ) as Record<string, number | boolean>;
    if (which === 1) this.setState({ gamepad1: { ...this.state.gamepad1, ...defined } });
    else this.setState({ gamepad2: { ...this.state.gamepad2, ...defined } });
  }

  resetGamepad(which?: 1 | 2): void {
    if (which === undefined) this.setState({ gamepad1: emptyGamepad(), gamepad2: emptyGamepad() });
    else if (which === 1) this.setState({ gamepad1: emptyGamepad() });
    else this.setState({ gamepad2: emptyGamepad() });
  }

  enableGamepad(): void {
    this.setState({ gamepadEnabled: true });
    if (this.state.status === 'connected') this.startGamepadLoop();
  }

  disableGamepad(): void {
    this.stopGamepadLoop();
    this.resetGamepad();
    // One final zeroed frame shortens the robot's ~500ms watchdog window.
    this.send(encodeGamepadState(emptyGamepad(), emptyGamepad()));
    this.setState({ gamepadEnabled: false });
  }
}
