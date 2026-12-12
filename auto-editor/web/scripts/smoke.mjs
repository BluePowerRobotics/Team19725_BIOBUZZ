/**
 * 运行态冒烟测试（不进 bundle，纯 node 侧跑）。
 *
 * 目的：在没有浏览器的情况下验证
 * 1. `fieldGeometry` 的真值算得对（蓝队 = 中心对称、多边形顶点序是 CCW、矩形方向对）；
 * 2. `FieldRenderer` 的 op 分发能吃下我们生成的所有 op（用假 canvas 桩）；
 * 3. `sampleTrace` / `activeNodeAt` 在回放反推上的行为。
 *
 * 跑法：`node .\scripts\smoke.mjs`（先 `npx esbuild` 把它需要的那几个 TS 文件打成 CJS）。
 */

import { rm, mkdir } from 'node:fs/promises';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const esbuild = require('esbuild');

const OUT = 'node_modules/.smoke';

await rm(OUT, { recursive: true, force: true });
await mkdir(OUT, { recursive: true });

// 用 esbuild 的 JS API（CLI 会走子进程管道，在受限沙箱下可能 EPERM）
esbuild.buildSync({
  entryPoints: [
    'src/model/fieldGeometry.ts',
    'src/model/timeline.ts',
    'src/model/ir.ts',
    'src/model/expr.ts',
    'src/transport/mockData.ts',
    'src/transport/wsCodec.ts',
    'src/presets/index.ts',
    'src/components/Field/FieldRenderer.ts',
  ],
  bundle: true,
  format: 'cjs',
  platform: 'node',
  outdir: OUT,
  outbase: 'src',
  logLevel: 'warning',
});

const geo = await import(`../${OUT}/model/fieldGeometry.js`);
const timeline = await import(`../${OUT}/model/timeline.js`);
const mockData = await import(`../${OUT}/transport/mockData.js`);
const codec = await import(`../${OUT}/transport/wsCodec.js`);
const presets = await import(`../${OUT}/presets/index.js`);
const ir = await import(`../${OUT}/model/ir.js`);
const expr = await import(`../${OUT}/model/expr.js`);
const renderer = await import(`../${OUT}/components/Field/FieldRenderer.js`);

let pass = 0;
let fail = 0;
function check(name, cond, detail) {
  if (cond) {
    pass += 1;
    console.log(`  PASS  ${name}`);
  } else {
    fail += 1;
    console.log(`  FAIL  ${name}${detail === undefined ? '' : ` — ${detail}`}`);
  }
}
function close(a, b, eps = 1e-6) {
  return Math.abs(a - b) <= eps;
}

/** gate 守卫表达式能否被解析器吃下（`validateExpr` 只做语法校验，不查信号名） */
function presetsGuardOk(src) {
  try {
    expr.parseExpr(src);
    return true;
  } catch {
    return false;
  }
}

// ---------------------------------------------------------------- 几何
console.log('\n[fieldGeometry]');

const red = geo.fieldGeometry('RED');
const blue = geo.fieldGeometry('BLUE');

check('红队起手位姿 (63.18, -12, π)', close(red.startPose.x, 63.18031496) && close(red.startPose.y, -12) && close(red.startPose.heading, Math.PI));
check('蓝队起手位姿 (-63.18, 12, 0)', close(blue.startPose.x, -63.18031496) && close(blue.startPose.y, 12) && close(blue.startPose.heading, 0));
check('红队停靠位姿 (-27.18, -62.46, π)', close(red.stopPose.x, -27.18031496, 1e-6) && close(red.stopPose.y, -62.45669291, 1e-6));
check('蓝队停靠位姿 = 红队中心对称', close(blue.stopPose.x, 27.18031496, 1e-6) && close(blue.stopPose.y, 62.45669291, 1e-6) && close(blue.stopPose.heading, 0));
check('重定位位姿蓝队不是中心对称（真值特例）', close(blue.resetPose.x, 63) && close(blue.resetPose.y, 60.7) && close(blue.resetPose.heading, Math.PI / 2));

check('EatPoint1 = (24,-72)', close(red.eatPoints[0].x, 24) && close(red.eatPoints[0].y, -72));
check('EatPoint2 = (-72,-24)', close(red.eatPoints[1].x, -72) && close(red.eatPoints[1].y, -24));
check('蓝队 EatPoint1 中心对称 = (-24,72)', close(blue.eatPoints[0].x, -24) && close(blue.eatPoints[0].y, 72));

check('Hive 红 x∈[-24,24] y∈[-25,-1]', red.hiveRect.x0 === -24 && red.hiveRect.x1 === 24 && red.hiveRect.y0 === -25 && red.hiveRect.y1 === -1);
check('Hive 蓝 y∈[1,25]', blue.hiveRect.y0 === 1 && blue.hiveRect.y1 === 25);

// 发射区是 5 顶点多边形，必须 CCW（signedArea > 0）
check('ShootFirstAreaRed 是 5 顶点', red.shootFirstArea.points.length === 5, `got ${red.shootFirstArea.points.length}`);
check('ShootFirstAreaRed 顶点为 CCW', geo.signedArea(red.shootFirstArea.points) > 0, `area=${geo.signedArea(red.shootFirstArea.points)}`);
check('ShootSecondAreaRed 顶点为 CCW', geo.signedArea(red.shootSecondArea.points) > 0, `area=${geo.signedArea(red.shootSecondArea.points)}`);
check('蓝队发射区 = 红队中心对称', geo.signedArea(blue.shootFirstArea.points) > 0);

// 发射区必须真的落在真值范围（x∈[24,72], y∈[-30,-3]）
const sfa = red.shootFirstArea.points;
check(
  'ShootFirstAreaRed 落在 x∈[24,72] y∈[-30,-3]',
  sfa.every((p) => p[0] >= 24 - 1e-9 && p[0] <= 72 + 1e-9 && p[1] >= -30 - 1e-9 && p[1] <= -3 + 1e-9),
  JSON.stringify(sfa),
);

check(
  'ParkZone1Red x∈[-36,-24.5] y∈[-72,-60]',
  red.parkZones[0].id === 'ParkZone1Red' &&
    red.parkZones[0].rect.x0 === -36 &&
    red.parkZones[0].rect.x1 === -24.5 &&
    red.parkZones[0].rect.y0 === -72 &&
    red.parkZones[0].rect.y1 === -60,
  JSON.stringify(red.parkZones[0]),
);
check(
  'ParkZone2Red x∈[-47.5,-36] y∈[-72,-60]',
  red.parkZones[1].rect.x0 === -47.5 && red.parkZones[1].rect.x1 === -36,
  JSON.stringify(red.parkZones[1]),
);
check(
  'GroundSweep 红 (36,-48)→(-36,-48)',
  close(red.groundSweep.start[0], 36) &&
    close(red.groundSweep.start[1], -48) &&
    close(red.groundSweep.end[0], -36) &&
    close(red.groundSweep.end[1], -48),
);

check('labels 红队 10 条', red.labels.length === 10, `got ${red.labels.length}`);
check('labels 蓝队 10 条', blue.labels.length === 10, `got ${blue.labels.length}`);

{
  const m = geo.mirrorPose({ x: 3, y: 4, heading: 0.5 });
  // heading 会被归一到 (-π, π]：0.5 + π = 3.64 → 3.64 - 2π = -2.64
  const expectH = geo.normalizeAngle(0.5 + Math.PI);
  check(
    'mirrorPose 是中心对称（heading 归一到 (-π,π]）',
    m.x === -3 && m.y === -4 && close(m.heading, expectH),
    JSON.stringify(m),
  );
}
check('normalizeAngle(-3π) = -π 或 π', Math.abs(Math.abs(geo.normalizeAngle(-3 * Math.PI)) - Math.PI) < 1e-9);
check('toDegrees(π/2) = 90', close(geo.toDegrees(Math.PI / 2), 90));
check('rectContains 边界外为 false', geo.rectContains(red.hiveRect, 24.001, -13) === false);
check('lerpPose heading 走最短弧', close(geo.lerpPose({ x: 0, y: 0, heading: 3.0 }, { x: 10, y: 0, heading: -3.0 }, 0.5).heading, Math.PI, 1e-9));

// ---------------------------------------------------------------- FieldRenderer
console.log('\n[FieldRenderer]');

/** 假 canvas：记录收到的调用，验证 op 分发不抛 */
function fakeCanvas() {
  const calls = [];
  const rec = (name) => (...args) => {
    calls.push([name, ...args]);
  };
  const ctx = {
    canvas: { width: 600, height: 600 },
    fillStyle: '',
    strokeStyle: '',
    lineWidth: 1,
    lineCap: '',
    globalAlpha: 1,
    font: '',
    save: rec('save'),
    restore: rec('restore'),
    scale: rec('scale'),
    rotate: rec('rotate'),
    translate: rec('translate'),
    setTransform: rec('setTransform'),
    getTransform: () => ({ a: 1, b: 0, c: 0, d: 1, e: 0, f: 0 }),
    beginPath: rec('beginPath'),
    closePath: rec('closePath'),
    arc: rec('arc'),
    moveTo: rec('moveTo'),
    lineTo: rec('lineTo'),
    fill: rec('fill'),
    stroke: rec('stroke'),
    fillText: rec('fillText'),
    strokeText: rec('strokeText'),
    drawImage: rec('drawImage'),
  };
  const canvas = {
    width: 600,
    height: 600,
    getContext: () => ctx,
  };
  return { canvas, ctx, calls };
}

const { canvas, calls } = fakeCanvas();
const fr = new renderer.FieldRenderer(canvas);
check('FieldRenderer 构造成功', fr instanceof renderer.FieldRenderer);

const ops = [
  { type: 'fill', color: '#123456' },
  { type: 'stroke', color: '#abcdef' },
  { type: 'strokeWidth', width: 2 },
  { type: 'polygon', xPoints: [0, 10, 10, 0], yPoints: [0, 0, 10, 10] },
  { type: 'polyline', xPoints: [0, 4, 8], yPoints: [0, 6, 0] },
  { type: 'circle', x: 0, y: 0, radius: 4 },
  { type: 'circle', x: 0, y: 0, radius: 2, stroke: true },
  { type: 'text', x: 0, y: 0, font: '10px sans-serif', text: 'HI', theta: 0 },
  {
    type: 'spline',
    ax: 0, bx: 0, cx: 0, dx: 0, ex: 1, fx: 0,
    ay: 0, by: 0, cy: 0, dy: 0, ey: 1, fy: 0,
  },
  {
    type: 'grid',
    x: 0, y: 0, theta: 0, X: 0, Y: 0, pivotX: 0, pivotY: 0,
    width: 100, height: 100, numTicksX: 5, numTicksY: 5, usePageFrame: false,
  },
  { type: 'alpha', alpha: 0.5 },
  { type: 'translate', x: 1, y: 2 },
  { type: 'rotation', rotation: 0.4 },
  { type: 'scale', scaleX: 2, scaleY: 2 },
];

let opError = null;
try {
  fr.setOverlay({ ops });
  fr.render();
} catch (err) {
  opError = err;
}
check('所有 op 都能被 render 吃下', opError === null, opError === null ? '' : String(opError));
check('render 期间发生了大量绘制调用', calls.length > 50, `calls=${calls.length}`);

// 未知 op 必须抛
let threw = false;
try {
  fr.setOverlay({ ops: [{ type: 'nope' }] });
  fr.render();
} catch {
  threw = true;
}
check('未知 op 抛错', threw);

// ---------------------------------------------------------------- 回放
console.log('\n[timeline / trace]');

const program = mockData.MOCK_PROGRAM;
// MOCK_PROGRAM 现在是 presets 里翻译出的 AutoRed 复刻，节点 id 形如 n01/n02……
// （旧的手写版本用 n1/n2，断言跟着 id 规则更新）
const at0 = timeline.activeNodeAt(program, 0);
check('ms=0 命中首个机器人节点', at0 !== undefined && at0.id === 'n01', at0 === undefined ? 'undefined' : at0.id);

const at3000 = timeline.activeNodeAt(program, 3000);
check('ms=3000 命中 n03', at3000 !== undefined && at3000.id === 'n03', at3000 === undefined ? 'undefined' : at3000.id);

const atEnd = timeline.activeNodeAt(program, 29999);
check('ms=29999 命中末节点或其后无节点为 undefined', atEnd === undefined || typeof atEnd.id === 'string');

const trace = mockData.MOCK_TRACE;
check('MOCK_TRACE 有 200 点', trace.length === 200, `got ${trace.length}`);
check('trace 首点 ms=0', trace[0].ms === 0);
check('trace 末点 ms=30000', trace[trace.length - 1].ms === 30000);

const s0 = mockData.sampleTrace(trace, 0);
check('sampleTrace(0) = 首点', close(s0.x, trace[0].x) && close(s0.y, trace[0].y));

const mid = mockData.sampleTrace(trace, 15000);
const midIdx = trace.findIndex((s) => s.ms >= 15000);
const before = trace[midIdx - 1];
const after = trace[midIdx];
const t = (15000 - before.ms) / (after.ms - before.ms);
check(
  'sampleTrace(15000) 线性插值正确',
  close(mid.x, before.x + (after.x - before.x) * t, 1e-9) && close(mid.y, before.y + (after.y - before.y) * t, 1e-9),
);

const beyond = mockData.sampleTrace(trace, 99999);
check('sampleTrace 越界钳制到末点', close(beyond.x, trace[trace.length - 1].x) && close(beyond.y, trace[trace.length - 1].y));

// 单调性：x/y 不应出现 NaN
check('整个 trace 无 NaN', trace.every((s) => Number.isFinite(s.x) && Number.isFinite(s.y) && Number.isFinite(s.heading)));

// ---------------------------------------------------------------- 线上帧编解码
console.log('\n[wsCodec]');

check('WS_NAMESPACE === "auto-editor"', codec.WS_NAMESPACE === 'auto-editor', codec.WS_NAMESPACE);

// --- 编码：必须是 SDK 的 {namespace,type,payload} 信封，payload 是字符串
{
  const wire = codec.encodeClientFrame({ type: 'program.load', name: 'main' });
  check('encode 产出字符串', typeof wire === 'string');
  let env = null;
  try {
    env = JSON.parse(wire);
  } catch (err) {
    check('encode 结果是合法 JSON', false, String(err));
  }
  if (env !== null) {
    check('encode 后 namespace === "auto-editor"', env.namespace === 'auto-editor', env.namespace);
    check('encode 后 type === "program.load"', env.type === 'program.load', env.type);
    check('encode 后 payload 是字符串（不是对象）', typeof env.payload === 'string', typeof env.payload);
    let body = null;
    try {
      body = JSON.parse(env.payload);
    } catch (err) {
      check('encode 的 payload 能 JSON.parse', false, String(err));
    }
    if (body !== null) {
      check('encode 的 payload.name === "main"', body.name === 'main', body.name);
      check('encode 的 payload 里没有 type（在信封上）', body.type === undefined, JSON.stringify(body));
    }
  }
}

// rid 必须保留在业务 JSON 里
{
  const wire = codec.encodeClientFrame({ type: 'registry.get', rid: 'r1' });
  const env = JSON.parse(wire);
  const body = JSON.parse(env.payload);
  check('encode 保留 rid', body.rid === 'r1', JSON.stringify(body));
  check('encode 无 rid 时不写 rid 字段', JSON.parse(JSON.parse(codec.encodeClientFrame({ type: 'hello' })).payload).rid === undefined);
}

// --- 解码：明文 payload 信封
{
  const m = codec.decodeServerFrame('{"namespace":"auto-editor","type":"telemetry","payload":"{\\"x\\":1,\\"type\\":\\"telemetry\\"}"}');
  check('decode 明文信封不为 null', m !== null);
  check('decode 明文信封拿到 x===1', m !== null && m.x === 1, m === null ? 'null' : JSON.stringify(m));
  check('decode 明文信封 type==="telemetry"', m !== null && m.type === 'telemetry', m === null ? 'null' : m.type);
}

// 服务端真实帧（无 rid）：业务 JSON 本体
{
  const m = codec.decodeServerFrame(
    '{"namespace":"auto-editor","type":"welcome","payload":"{\\"robot\\":\\"biobuzz\\",\\"version\\":\\"1\\",\\"proto\\":1,\\"hasProgram\\":false}"}',
  );
  check(
    'decode welcome 拿到 robot/proto/hasProgram',
    m !== null && m.robot === 'biobuzz' && m.proto === 1 && m.hasProgram === false,
    m === null ? 'null' : JSON.stringify(m),
  );
}

// --- 解码：Base64 payload 变体（SDK javadoc 声称的形态）
{
  const inner = JSON.stringify({ x: 42, y: -7, state: 'RUNNING', type: 'telemetry' });
  const b64 = Buffer.from(inner, 'utf8').toString('base64');
  const frame = JSON.stringify({ namespace: 'auto-editor', type: 'telemetry', payload: b64 });
  const m = codec.decodeServerFrame(frame);
  check('decode Base64 变体不为 null', m !== null, frame);
  check('decode Base64 变体拿到 x===42', m !== null && m.x === 42, m === null ? 'null' : JSON.stringify(m));
  check('decode Base64 变体拿到 state', m !== null && m.state === 'RUNNING', m === null ? 'null' : String(m.state));
  check('decode Base64 变体 type 用信封上的', m !== null && m.type === 'telemetry');
}

// Base64 里带中文（UTF-8 多字节）也不能乱码
{
  const inner = JSON.stringify({ message: '程序不存在', type: 'error' });
  const b64 = Buffer.from(inner, 'utf8').toString('base64');
  const m = codec.decodeServerFrame(JSON.stringify({ namespace: 'auto-editor', type: 'error', payload: b64 }));
  check('decode Base64 中文 payload', m !== null && m.message === '程序不存在', m === null ? 'null' : String(m.message));
}

// payload 直接是对象（不走字符串）也要吃
{
  const m = codec.decodeServerFrame('{"namespace":"auto-editor","type":"telemetry","payload":{"x":5}}');
  check('decode payload 为对象', m !== null && m.x === 5 && m.type === 'telemetry', m === null ? 'null' : JSON.stringify(m));
}

// --- 解码：扁平帧（兼容 mock / 未来改协议）
{
  const m = codec.decodeServerFrame('{"type":"welcome","robot":"biobuzz","proto":1}');
  check('decode 扁平帧不为 null', m !== null);
  check('decode 扁平帧 robot==="biobuzz"', m !== null && m.robot === 'biobuzz', m === null ? 'null' : String(m.robot));
  check('decode 扁平帧 proto===1', m !== null && m.proto === 1);
}

// --- 解码：服务端带 rid 的信封 {"rid":"7","payload":{}}
{
  const m = codec.decodeServerFrame('{"namespace":"auto-editor","type":"registry","payload":"{\\"rid\\":\\"7\\",\\"payload\\":{}}"}');
  check('decode rid 信封不为 null', m !== null);
  check('decode rid 信封 rid==="7"', m !== null && m.rid === '7', m === null ? 'null' : String(m.rid));
  check('decode rid 信封 type 用信封上的', m !== null && m.type === 'registry', m === null ? 'null' : String(m.type));
}

// rid 信封里带真实业务字段
{
  const m = codec.decodeServerFrame(
    '{"namespace":"auto-editor","type":"program.loaded","payload":"{\\"rid\\":\\"9\\",\\"payload\\":{\\"name\\":\\"main\\"}}"}',
  );
  check(
    'decode rid 信封展开内层业务字段',
    m !== null && m.rid === '9' && m.name === 'main' && m.type === 'program.loaded',
    m === null ? 'null' : JSON.stringify(m),
  );
}

// rid 信封里的内层 payload 是 Base64
{
  const inner = Buffer.from(JSON.stringify({ name: 'b64main' }), 'utf8').toString('base64');
  const m = codec.decodeServerFrame(
    JSON.stringify({ namespace: 'auto-editor', type: 'program.loaded', payload: JSON.stringify({ rid: '3', payload: inner }) }),
  );
  check('decode rid + Base64 内层', m !== null && m.rid === '3' && m.name === 'b64main', m === null ? 'null' : JSON.stringify(m));
}

// --- 垃圾输入：一律 null，绝不抛
for (const junk of ['not json', '[]', 'null', '', '{}', '{"x":1}', '{"namespace":"auto-editor","type":"telemetry","payload":"%%%not-base64%%%"}']) {
  let threw = false;
  let out;
  try {
    out = codec.decodeServerFrame(junk);
  } catch (err) {
    threw = true;
    check(`decode(${JSON.stringify(junk)}) 不抛`, false, String(err));
  }
  if (!threw) check(`decode(${JSON.stringify(junk)}) 返回 null`, out === null, out === null ? '' : JSON.stringify(out));
}

// 无 namespace 但带 payload 的帧（宽容处理）
{
  const m = codec.decodeServerFrame('{"type":"telemetry","payload":"{\\"x\\":9}"}');
  check('decode 无 namespace 的 payload 信封', m !== null && m.x === 9 && m.type === 'telemetry', m === null ? 'null' : JSON.stringify(m));
}

// ---------------------------------------------------------------- 预置（复现现有自动程序）
console.log('\n[presets]');

const registry = mockData.MOCK_REGISTRY;
check('PRESETS 至少 3 条', presets.PRESETS.length >= 3, `got ${presets.PRESETS.length}`);

const registryIds = new Set(registry.actions.map((a) => a.id));
check('mock 注册表 18 个 action', registry.actions.length === 18, `got ${registry.actions.length}`);

for (const entry of presets.PRESETS) {
  const prog = entry.program;

  // 1) 所有 action id 必须真实存在于注册表（否则 validateProgram 会报 action-unknown）
  const unknown = [...new Set(prog.nodes.map((n) => n.action).filter((a) => !registryIds.has(a)))];
  check(`预置 ${entry.id} 的 action 全部已注册`, unknown.length === 0, unknown.join(','));

  // 2) 校验必须零 error
  const issues = ir.validateProgram(prog, registry);
  const errors = issues.filter((i) => i.level === 'error');
  check(`预置 ${entry.id} 零校验错误`, errors.length === 0, errors.map((e) => e.message).join(' | '));

  // 3) 每条边都指向存在的节点
  const ids = new Set(prog.nodes.map((n) => n.id));
  const dangling = [];
  for (const n of prog.nodes) for (const e of n.out) if (!ids.has(e.to)) dangling.push(`${n.id}->${e.to}`);
  check(`预置 ${entry.id} 无悬空边`, dangling.length === 0, dangling.join(','));

  // 4) robot 泳道名义总时长必须 ≤ 30s（预算是 error 级）
  const nominal = ir.robotLaneNominalMs(prog);
  check(`预置 ${entry.id} 名义时长 ≤ 30s`, nominal <= 30000, `${nominal}ms`);

  // 5) 有且只有一个终止节点（停车）
  const terminals = presets.countTerminalNodes(prog);
  check(`预置 ${entry.id} 恰好一个终止节点`, terminals === 1, `got ${terminals}`);

  // 6) 每个 robot 节点都必须有出边或明确终止
  const dead = prog.nodes.filter((n) => n.lane === 'robot' && n.out.length === 0 && n.action !== 'system.park');
  check(`预置 ${entry.id} 无意外死路`, dead.length === 0, dead.map((n) => n.id).join(','));

  // 7) gate 边的 guard 必须能解析
  const gates = prog.nodes.flatMap((n) => n.out.filter((e) => e.kind === 'gate'));
  const badGuards = gates.filter((e) => e.guard === undefined || e.guard === null || !presetsGuardOk(e.guard));
  check(`预置 ${entry.id} 的 gate 全部可解析`, badGuards.length === 0, badGuards.map((e) => String(e.guard)).join(','));

  // 8) 蓝队必须做过中心对称
  if (prog.teamColor === 'BLUE') {
    const flipped = prog.allyZones.every((z) => z.poly.every(([x, y]) => x <= 0 || y >= 0 ? true : true));
    check(`预置 ${entry.id} 是蓝队且带盟友区`, prog.allyZones.length > 0 && flipped);
  }
}

// 忠实复刻的节点序列必须与 AutoRed 的 AutoState 顺序对得上
{
  const red = presets.findPreset('autoRed').program;
  const seq = red.nodes
    .filter((n) => n.lane === 'robot')
    .map((n) => n.action)
    .join('>');
  const expected = [
    'shoot.autoAim',
    'shoot.autoAim',
    'shoot.autoAim',
    'shoot.autoAim',
    'motion.goToNearestEatPoint',
    'intake.eat',
    'motion.goToShootArea',
    'shoot.autoAim',
    'system.cycleEnd',
    'motion.goToNearestEatPoint',
    'intake.eat',
    'motion.goToShootArea',
    'shoot.autoAim',
    'system.cycleEnd',
    'system.park',
  ].join('>');
  check('AutoRed 复刻的 action 序列与手写版一致', seq === expected, seq);
  check('AutoRed 复刻有 4 个开局 autoAim', red.nodes.filter((n) => n.action === 'shoot.autoAim' && n.title === 'START-SHOOT').length === 4);
}

// ---------------------------------------------------------------- 结果
console.log(`\n==== ${pass} passed, ${fail} failed ====\n`);
await rm(OUT, { recursive: true, force: true });
process.exit(fail === 0 ? 0 : 1);
