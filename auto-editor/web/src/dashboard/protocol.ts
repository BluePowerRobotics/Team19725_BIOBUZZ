/**
 * FtcDashboard (port 8000) control-channel messages used by Auto Studio.
 * These are the raw JSON frames Dashboard 0.5.1 expects; the protocol is
 * independent from the 8081 Auto Editor namespace.
 */
export const GAMEPAD_FLOAT_FIELDS = [
  'left_stick_x',
  'left_stick_y',
  'right_stick_x',
  'right_stick_y',
  'left_trigger',
  'right_trigger',
] as const;

export const GAMEPAD_BOOL_FIELDS = [
  'dpad_up',
  'dpad_down',
  'dpad_left',
  'dpad_right',
  'a',
  'b',
  'x',
  'y',
  'guide',
  'start',
  'back',
  'left_bumper',
  'right_bumper',
  'left_stick_button',
  'right_stick_button',
  'touchpad',
] as const;

export interface GamepadState {
  left_stick_x: number;
  left_stick_y: number;
  right_stick_x: number;
  right_stick_y: number;
  left_trigger: number;
  right_trigger: number;
  dpad_up: boolean;
  dpad_down: boolean;
  dpad_left: boolean;
  dpad_right: boolean;
  a: boolean;
  b: boolean;
  x: boolean;
  y: boolean;
  guide: boolean;
  start: boolean;
  back: boolean;
  left_bumper: boolean;
  right_bumper: boolean;
  left_stick_button: boolean;
  right_stick_button: boolean;
  touchpad: boolean;
  [key: string]: number | boolean;
}

export function emptyGamepad(): GamepadState {
  const pad: Record<string, number | boolean> = {};
  for (const field of GAMEPAD_FLOAT_FIELDS) pad[field] = 0;
  for (const field of GAMEPAD_BOOL_FIELDS) pad[field] = false;
  return pad as GamepadState;
}

export interface DashboardRobotStatus {
  enabled?: boolean;
  available?: boolean;
  activeOpMode?: string;
  activeOpModeStatus?: string;
  warningMessage?: string;
  errorMessage?: string;
  batteryVoltage?: number;
  [key: string]: unknown;
}

export interface OpModeInfo {
  name: string;
  group?: string;
}

export interface ConfigVariable {
  type: string;
  value: unknown;
  enumClass?: string;
  enumValues?: string[];
  [key: string]: unknown;
}

export interface ConfigLeaf {
  /** Full dotted variable path, used as the SAVE_CONFIG key. */
  key: string;
  label: string;
  variable: ConfigVariable;
}

/** Fixed OpModes shipped by the Auto Studio backend (W7). */
export const BUILTIN_OPMODES: OpModeInfo[] = [
  { name: 'Auto Studio', group: 'Auto Studio' },
  { name: 'Auto Studio Pick Pose', group: 'Auto Studio' },
  { name: 'Auto Studio Gamepad Test', group: 'Auto Studio' },
];

export function encodeInitOpMode(opModeName: string): string {
  return JSON.stringify({ type: 'INIT_OP_MODE', opModeName });
}
export function encodeStartOpMode(): string {
  return JSON.stringify({ type: 'START_OP_MODE' });
}
export function encodeStopOpMode(): string {
  return JSON.stringify({ type: 'STOP_OP_MODE' });
}
export function encodeGetRobotStatus(): string {
  return JSON.stringify({ type: 'GET_ROBOT_STATUS' });
}
export function encodeGetConfig(): string {
  return JSON.stringify({ type: 'GET_CONFIG' });
}
export function encodeSaveConfig(configDiff: Record<string, ConfigVariable>): string {
  return JSON.stringify({ type: 'SAVE_CONFIG', configDiff });
}
export function encodeGamepadState(gamepad1: GamepadState, gamepad2: GamepadState): string {
  return JSON.stringify({ type: 'RECEIVE_GAMEPAD_STATE', gamepad1, gamepad2 });
}

/** Parse an incoming Dashboard frame. Returns null for non-JSON/irrelevant data. */
export function decodeDashboardFrame(data: unknown): Record<string, unknown> | null {
  if (typeof data !== 'string') {
    if (data && typeof data === 'object') return data as Record<string, unknown>;
    return null;
  }
  try {
    const parsed: unknown = JSON.parse(data);
    return parsed && typeof parsed === 'object' ? (parsed as Record<string, unknown>) : null;
  } catch {
    return null;
  }
}

const CONFIG_SCALAR_TYPES = new Set([
  'int',
  'integer',
  'long',
  'double',
  'float',
  'boolean',
  'bool',
  'string',
  'enum',
  'char',
  'short',
  'byte',
]);

function isConfigVariable(value: unknown): value is ConfigVariable {
  if (!value || typeof value !== 'object' || Array.isArray(value)) return false;
  const record = value as Record<string, unknown>;
  return typeof record.type === 'string' && CONFIG_SCALAR_TYPES.has(record.type) && 'value' in record;
}

/**
 * Flatten an FtcDashboard `configRoot` tree into dotted leaf entries. The
 * Dashboard serialises Java class hierarchy as nested objects; only the
 * `{type,value}` leaves are mutable configuration variables.
 */
export function flattenConfig(root: unknown, keyPrefix: string[] = []): ConfigLeaf[] {
  const out: ConfigLeaf[] = [];
  if (!root || typeof root !== 'object') return out;
  if (Array.isArray(root)) {
    root.forEach((entry, index) => out.push(...flattenConfig(entry, [...keyPrefix, String(index)])));
    return out;
  }
  if (isConfigVariable(root)) {
    const key = keyPrefix.join('.');
    return [{ key, label: key || '(root)', variable: root }];
  }
  for (const [key, value] of Object.entries(root as Record<string, unknown>)) {
    if (key === 'variables' || key === 'ancestors') continue;
    out.push(...flattenConfig(value, [...keyPrefix, key]));
  }
  return out;
}

/** Coerce the UI's string input to the Dashboard variable's wire type. */
export function coerceConfigValue(variable: ConfigVariable, raw: string | boolean): unknown {
  const type = variable.type;
  if (type === 'boolean' || type === 'bool') {
    return typeof raw === 'boolean' ? raw : raw === 'true' || raw === '1';
  }
  if (['int', 'integer', 'long', 'short', 'byte'].includes(type)) {
    const n = Number(raw);
    if (!Number.isFinite(n)) throw new Error('请输入整数');
    return Math.trunc(n);
  }
  if (['double', 'float'].includes(type)) {
    const n = Number(raw);
    if (!Number.isFinite(n)) throw new Error('请输入数字');
    return n;
  }
  return String(raw);
}
