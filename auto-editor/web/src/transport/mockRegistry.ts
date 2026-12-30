/**
 * Static mirror of BuiltinActions.registry().descriptorsJson() for offline
 * Mock mode and for tests. The real robot always sends the authoritative
 * registry in `welcome` / `registry.get`; nothing in the UI hard-codes action
 * lists beyond this fallback.
 */
import type { ActionDescriptor, ApplyMode, ParamSpec, ParamType, ParamValue, RefKind } from '../ir/types';

interface SpecOptions {
  min?: number;
  max?: number;
  unit?: string;
  ref?: RefKind;
}

function spec(
  name: string,
  type: ParamType,
  defaultValue: ParamValue,
  apply: ApplyMode,
  opts: SpecOptions = {},
): ParamSpec {
  const out: ParamSpec = { name, type, default: defaultValue, apply };
  if (opts.min != null) out.min = opts.min;
  if (opts.max != null) out.max = opts.max;
  if (opts.unit != null) out.unit = opts.unit;
  if (opts.ref && opts.ref !== 'none') out.ref = opts.ref;
  if (type === 'enum') out.options = [];
  return out;
}

function num(name: string, defaultValue: number, min: number, max: number, apply: ApplyMode, unit = ''): ParamSpec {
  return spec(name, 'number', defaultValue, apply, { min, max, unit });
}

function integer(name: string, defaultValue: number, min: number, max: number, apply: ApplyMode, unit = ''): ParamSpec {
  return spec(name, 'integer', defaultValue, apply, { min, max, unit });
}

const EVENTS = ['ON_DONE', 'ON_TIMEOUT'];

export const BUILTIN_REGISTRY: ActionDescriptor[] = [
  {
    id: 'wait',
    title: '等待',
    category: 'Utility',
    description: '按秒等待（live 参数下一控制周期生效）',
    params: [num('seconds', 1.0, 0.0, 120.0, 'live', 's')],
    events: EVENTS,
  },
  {
    id: 'motion.followPath',
    title: '沿路径移动',
    category: 'Motion',
    description: '按导入的可视化器 v3 路径执行 Road Runner 轨迹',
    params: [
      spec('path', 'string', '', 'nextNode', { ref: 'path' }),
      num('maxWheelVel', 40.0, 5.0, 80.0, 'nextNode', 'in/s'),
    ],
    events: EVENTS,
  },
  {
    id: 'motion.goTo',
    title: '直线移动到坐标',
    category: 'Motion',
    description: '直线移动到 (x, y) 并转到 headingDeg（线性朝向插值）',
    params: [
      num('x', 0.0, -200.0, 200.0, 'nextNode', 'in'),
      num('y', 0.0, -200.0, 200.0, 'nextNode', 'in'),
      num('headingDeg', 0.0, -720.0, 720.0, 'nextNode', 'deg'),
      num('maxWheelVel', 40.0, 5.0, 80.0, 'nextNode', 'in/s'),
    ],
    events: EVENTS,
  },
  {
    id: 'score.cycle',
    title: '发射一组',
    category: 'Score',
    description: '固定炮台参数预转并供球发射；rpmTrim 为 live 参数',
    params: [
      num('rpmTrim', 0.0, -400.0, 400.0, 'live', 'rpm'),
      num('yawBig', 0.0, -1.0, 1.0, 'nextNode'),
      num('pitchBig', 0.25, 0.0, 1.0, 'nextNode'),
      num('yawSmall', -0.2, -1.0, 1.0, 'nextNode'),
      num('pitchSmall', 0.22, 0.0, 1.0, 'nextNode'),
      integer('bigSpeed', 0, 0.0, 3000.0, 'nextNode'),
      integer('smallSpeed', 1345, 0.0, 3000.0, 'nextNode'),
      integer('shotCount', 4, 1.0, 10.0, 'nextNode'),
      num('preSpinSec', 0.5, 0.0, 5.0, 'nextNode', 's'),
      num('holdSec', 1.5, 0.1, 5.0, 'live', 's'),
      num('gapSec', 0.35, 0.0, 3.0, 'nextNode', 's'),
    ],
    events: EVENTS,
  },
  {
    id: 'intake.eat',
    title: '集球',
    category: 'Intake',
    description: '吸球机构运行指定秒数后停止',
    params: [num('seconds', 1.5, 0.05, 30.0, 'live', 's')],
    events: EVENTS,
  },
  {
    id: 'intake.shovelDown',
    title: '铲子放下',
    category: 'Intake',
    description: '一次性动作：设置铲子位置',
    params: [],
    events: EVENTS,
  },
  {
    id: 'intake.shovelUp',
    title: '铲子收起',
    category: 'Intake',
    description: '一次性动作：设置铲子位置',
    params: [],
    events: EVENTS,
  },
  {
    id: 'system.stop',
    title: '安全停止',
    category: 'Utility',
    description: '底盘归零、集球器停止、炮台收拢',
    params: [],
    events: EVENTS,
  },
];

export function cloneRegistry(): ActionDescriptor[] {
  return JSON.parse(JSON.stringify(BUILTIN_REGISTRY)) as ActionDescriptor[];
}
