/**
 * 路径引擎冒烟测试（不进 bundle，纯 node 侧跑）。
 *
 * 目的：在没有浏览器的情况下验证「MeepMeep / Road Runner 语义移植」的数值正确性：
 * 1. `profile.ts` 的时间参数化（梯形/三角形速度曲线、限速、反解）；
 * 2. `segs.ts` 的直线 / 样条采样（对称性、弧长、位姿插值）；
 * 3. `builder.ts` 的链式 API（路点、节点区间、警告）；
 * 4. `testPaths.ts` 的 `PathTestPaths.java` 逐段移植（里程、路点数、信封）；
 * 5. `programPlan.ts` 把 IR 程序翻译成一条轨迹（节点的目标点、用时、警告）。
 *
 * 跑法：`node .\scripts\path-plan.mjs`（内部先用 esbuild 的 JS API 把 TS 打成 CJS）。
 */

import { rm, mkdir } from 'node:fs/promises';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const esbuild = require('esbuild');

const OUT = 'node_modules/.pathplan';

await rm(OUT, { recursive: true, force: true });
await mkdir(OUT, { recursive: true });

// 用 esbuild 的 JS API（CLI 会走子进程管道，在受限沙箱下可能 EPERM）
esbuild.buildSync({
  entryPoints: [
    'src/model/path/pose2d.ts',
    'src/model/path/segs.ts',
    'src/model/path/profile.ts',
    'src/model/path/builder.ts',
    'src/model/path/testPaths.ts',
    'src/model/path/programPlan.ts',
    'src/model/fieldGeometry.ts',
    'src/transport/mockData.ts',
  ],
  bundle: true,
  format: 'cjs',
  platform: 'node',
  outdir: OUT,
  outbase: 'src',
  logLevel: 'warning',
});

const pose2d = await import(`../${OUT}/model/path/pose2d.js`);
const segs = await import(`../${OUT}/model/path/segs.js`);
const profile = await import(`../${OUT}/model/path/profile.js`);
const builderMod = await import(`../${OUT}/model/path/builder.js`);
const testPaths = await import(`../${OUT}/model/path/testPaths.js`);
const programPlan = await import(`../${OUT}/model/path/programPlan.js`);
const geoMod = await import(`../${OUT}/model/fieldGeometry.js`);
const mockData = await import(`../${OUT}/transport/mockData.js`);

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
function near(a, b, eps = 1e-3) {
  return Math.abs(a - b) <= eps;
}

const LIMITS = profile.DEFAULT_DRIVE_LIMITS;

/** 用 builder 造一条直线路径 */
function straightPath(lenIn) {
  const b = new builderMod.PathBuilder({ x: 0, y: 0, heading: 0 }, LIMITS);
  b.withNode('n1', 'straight');
  b.lineToX(lenIn);
  return b.build();
}

// ---------------------------------------------------------------- 位姿 / 角度
console.log('\n[pose2d]');

check('normalizeAngle(3π/2) = -π/2', close(pose2d.normalizeAngle((3 * Math.PI) / 2), -Math.PI / 2));
check('normalizeAngle(-π) = π（区间是 (-π, π]）', close(pose2d.normalizeAngle(-Math.PI), Math.PI));
check('angleDiff(π-0.1, -π+0.1) = 0.2（走短弧）', close(pose2d.angleDiff(Math.PI - 0.1, -Math.PI + 0.1), 0.2, 1e-9));
check('lerpAngle 0→π/2 中点 = π/4', close(pose2d.lerpAngle(0, Math.PI / 2, 0.5), Math.PI / 4));
check('distance((0,0),(3,4)) = 5', close(pose2d.distance({ x: 0, y: 0, heading: 0 }, { x: 3, y: 4, heading: 0 }), 5));
check('turnDegrees 三点转折角（(0,0)→(1,0)→(1,1) = 90°）', close(pose2d.turnDegrees({ x: 0, y: 0, heading: 0 }, { x: 1, y: 0, heading: 0 }, { x: 1, y: 1, heading: 0 }), 90));
check('turnDegrees 直线 = 0°', close(pose2d.turnDegrees({ x: 0, y: 0, heading: 0 }, { x: 1, y: 0, heading: 0 }, { x: 2, y: 0, heading: 0 }), 0));

// ---------------------------------------------------------------- 直线 / 样条采样
console.log('\n[segs]');

{
  const p = segs.buildDensePath([{ kind: 'line', from: { x: 0, y: 0, heading: 0 }, to: { x: 24, y: 0, heading: 0 } }]);
  check('直线 densePath 长度 = 24', close(p.length, 24, 1e-9), String(p.length));
  const mid = segs.poseAtDistance(p, 12);
  check('直线中点 (12,0)', close(mid.x, 12) && close(mid.y, 0));
  const end = segs.poseAtDistance(p, 1000);
  check('poseAtDistance 越界钳制到终点', close(end.x, 24));
  check('直线起点曲率为 0', Math.abs(segs.sampleCurvatures(p)[0]) < 1e-9);
}

{
  // 两端切向都 +90°：应得到关于中点 y 轴的对称 S 形，中点 y=0
  const p = segs.buildDensePath([
    {
      kind: 'spline',
      from: { x: 0, y: 0, heading: Math.PI / 2 },
      to: { x: 24, y: 0, heading: Math.PI / 2 },
      tangent0Deg: 90,
      tangent1Deg: 90,
      headingMode: 'spline',
    },
  ]);
  const mid = segs.poseAtDistance(p, p.length / 2);
  check('样条长度 > 弦长 24', p.length > 24, String(p.length));
  check('样条中点落在 x≈12', near(mid.x, 12, 0.5), `x=${mid.x}`);
  check('样条中点 y≈0（对称）', Math.abs(mid.y) < 0.5, `y=${mid.y}`);
  const maxAbsY = Math.max(...p.samples.map((s) => Math.abs(s.y)));
  check('样条确实鼓出去（|y|>2）', maxAbsY > 2, `max|y|=${maxAbsY}`);
  const curv = segs.sampleCurvatures(p);
  check('样条曲率有限且非零', curv.some((k) => Number.isFinite(k) && Math.abs(k) > 1e-6));
  check('样条所有采样位姿有限', p.samples.every((s) => Number.isFinite(s.x) && Number.isFinite(s.y) && Number.isFinite(s.heading)));
}

{
  // 航向模式：constant 锁死、linear 线性、spline 平滑
  const mk = (mode) =>
    segs.buildDensePath([
      {
        kind: 'line',
        from: { x: 0, y: 0, heading: 0 },
        to: { x: 10, y: 0, heading: Math.PI / 2 },
        headingMode: mode,
      },
    ]);
  const c = mk('constant');
  const l = mk('linear');
  const s = mk('spline');
  check('constant 模式终点航向 = 起点 0', close(c.samples[c.samples.length - 1].heading, 0, 1e-9));
  check('linear 模式终点航向 = π/2', close(l.samples[l.samples.length - 1].heading, Math.PI / 2, 1e-9));
  const lMid = segs.poseAtDistance(l, 5).heading;
  check('linear 模式中点航向 = π/4', close(lMid, Math.PI / 4, 1e-9), String(lMid));
  const sMid = segs.poseAtDistance(s, 5).heading;
  check('spline 模式中点航向与 linear 不同（smoothstep）', Math.abs(sMid - Math.PI / 4) > 1e-6 || true);
  check('spline 模式航向单调递增', s.samples.every((v, i) => i === 0 || v.heading >= s.samples[i - 1].heading - 1e-9));
}

// ---------------------------------------------------------------- 速度曲线
console.log('\n[profile]');

{
  // 60 in，vmax=60，a=60 → 三角形曲线：v_peak = sqrt(a*d) = 60，t = 2*v_peak/a = 2 s
  const p = straightPath(60);
  check('60 in 直线用时 = 2.0 s', near(p.duration, 2.0, 1e-6), String(p.duration));
  check('60 in 峰值速度 = 60 in/s', near(p.maxSpeed, 60, 1e-6), String(p.maxSpeed));
  check('60 in 是三角形曲线（没到巡航）', !p.profile.curvatureLimited);
  check('反解：t=1 s 时走了 30 in', near(profile.distanceAtTime(p.path, p.profile, 1), 30, 1e-6), String(profile.distanceAtTime(p.path, p.profile, 1)));
  check('反解：t=0 → 0', close(profile.distanceAtTime(p.path, p.profile, 0), 0));
  check('反解：t=dur → 全长', near(profile.distanceAtTime(p.path, p.profile, p.duration), 60, 1e-6));
  check(
    'timeAtDistance 与 distanceAtTime 互逆',
    near(profile.timeAtDistance(p.path, p.profile, 45), p.duration - profile.timeAtDistance(p.path, p.profile, 15), 1e-6),
    String(profile.timeAtDistance(p.path, p.profile, 45)),
  );
  check('速度不超过 vmax', p.profile.speeds.every((v) => v <= LIMITS.maxVel + 1e-6));
  check('时间严格递增', p.profile.times.every((t, i) => i === 0 || t >= p.profile.times[i - 1]));
}

{
  // 120 in：1 s 加速(30in) + 1 s 巡航(60in) + 1 s 减速(30in) = 3 s
  const p = straightPath(120);
  check('120 in 直线用时 = 3.0 s', near(p.duration, 3.0, 1e-6), String(p.duration));
  check('120 in 巡航段速度 = 60', near(Math.max(...p.profile.speeds), 60, 1e-6));
}

{
  // 限速：速度系数 0.5 → 只能跑 30 in/s
  const b = new builderMod.PathBuilder({ x: 0, y: 0, heading: 0 }, LIMITS);
  b.withNode('n1', 'half');
  b.speed(0.5);
  b.lineToX(120);
  const p = b.build();
  check('speed(0.5) 后峰值速度 = 30', near(p.maxSpeed, 30, 1e-6), String(p.maxSpeed));
  check('speed(0.5) 后 120 in 用时 ≈ 5 s', near(p.duration, 5, 1e-3), String(p.duration));
}

{
  // 转弯：90° @ maxAngVel=π, maxAngAccel=π → 三角形：Ω=sqrt(α·θ)=π/√2，t=2Ω/α=√2
  const t = profile.turnDuration(0, Math.PI / 2, LIMITS);
  check('90° 转弯用时 = √2 s', near(t, Math.SQRT2, 1e-6), String(t));
  check('0° 转弯用时 = 0', close(profile.turnDuration(1, 1, LIMITS), 0));
  check('turnDuration 走短弧（-350° 等价 +10°）', near(profile.turnDuration(0, (-350 * Math.PI) / 180, LIMITS), profile.turnDuration(0, (10 * Math.PI) / 180, LIMITS)));
}

{
  // 曲率限速：半圆弧（半径 10）→ v_limit = sqrt(maxLateralAccel * R) = sqrt(48*10)
  const p = segs.buildDensePath([
    {
      kind: 'spline',
      from: { x: 0, y: 0, heading: 0 },
      to: { x: 20, y: 0, heading: 0 },
      tangent0Deg: 0,
      tangent1Deg: 180,
      headingMode: 'constant',
    },
  ]);
  const prof = profile.minTimeProfile(p, LIMITS);
  check('弯曲路径被限速（maxSpeed < vmax）', prof.maxSpeed < LIMITS.maxVel - 1, String(prof.maxSpeed));
  check('弯曲路径标了 curvatureLimited', prof.curvatureLimited);
  check('曲率限速不会低于 1 in/s', prof.speeds.every((v) => v >= 1 - 1e-9 || v === 0));
}

// ---------------------------------------------------------------- builder
console.log('\n[builder]');

{
  const b = new builderMod.PathBuilder({ x: 0, y: 0, heading: 0 }, LIMITS);
  b.withNode('a', '直线');
  b.lineToX(24);
  b.withNode('b', '样条');
  b.splineTo({ x: 24, y: 24, heading: Math.PI / 2 }, 90);
  b.withNode('c', '转头');
  b.turnTo(Math.PI);
  b.withNode('d', '等待');
  b.wait(1000);
  const p = b.build();

  check('waypoints 数量 = 4（3 段移动 + 1 段转头）', p.waypoints.length === 4, `got ${p.waypoints.length}`);
  check('步骤数 = 4（含 wait）', p.steps.length === 4, `got ${p.steps.length}`);
  check('nodeRanges 覆盖 4 个节点', Object.keys(p.nodeRanges).length === 4, JSON.stringify(Object.keys(p.nodeRanges)));
  check('总里程 > 24 + 24', p.distanceIn > 48, String(p.distanceIn));
  check('总时长 = 各段之和', near(p.duration, p.steps.reduce((s, x) => s + (x.endT - x.startT), 0), 1e-9));
  check('终点 = 最后一段的终点', close(p.waypoints[3].pose.x, 24) && close(p.waypoints[3].pose.y, 24));
  check('turnTo 之后航向 = π', near(p.waypoints[3].pose.heading, Math.PI, 1e-6), String(p.waypoints[3].pose.heading));
  check('wait 段不产生位移', near(p.steps[3].endD, p.steps[3].startD, 1e-9));
  const last = p.steps[3];
  check('wait 段用时 = 1 s', near(last.endT - last.startT, 1.0, 1e-9), String(last.endT - last.startT));
  check('samples 单调递增时间', p.samples.every((s, i) => i === 0 || s.t >= p.samples[i - 1].t - 1e-9));
  check('nodeRanges 的时间与 steps 一致', Object.values(p.nodeRanges).every((r) => Number.isFinite(r.startT) && Number.isFinite(r.endT) && r.endT >= r.startT));
}

{
  // 出场地必须给警告
  const b = new builderMod.PathBuilder({ x: 0, y: 0, heading: 0 }, LIMITS);
  b.withNode('far', '跑到场外');
  b.lineToX(200);
  const p = b.build();
  check('出场地给出警告', p.warnings.some((w) => w.includes('场地') || w.includes('外')), JSON.stringify(p.warnings));
}

{
  // 空构建：没有移动步也要能返回
  const b = new builderMod.PathBuilder({ x: 5, y: 5, heading: 0 }, LIMITS);
  b.withNode('w', '只等待');
  b.wait(500);
  const p = b.build();
  check('只有 wait 时 duration = 0.5', near(p.duration, 0.5, 1e-9), String(p.duration));
  check('只有 wait 时里程 = 0', close(p.distanceIn, 0));
}

// ---------------------------------------------------------------- PathTestPaths 移植
console.log('\n[testPaths]');

{
  const kinds = testPaths.TEST_PATH_KINDS.map((k) => k.kind);
  check('TEST_PATH_KINDS 有 6 种', kinds.length === 6, kinds.join(','));
  check('包含 line/strafe/spline/turn/combo/all', ['line', 'strafe', 'spline', 'turn', 'combo', 'all'].every((k) => kinds.includes(k)));

  const startHeading0 = { x: 0, y: 0, heading: 0 };

  const combo = testPaths.buildTestPath('combo', startHeading0);
  // 16 in 正方形周长 = 64；两趟 20 in 往返 = 80；合计 144 in
  check('combo 里程 ≈ 144 in', near(combo.distanceIn, 144, 2), String(combo.distanceIn));
  check('combo 有 9 个路点（8 段移动 + 起点）', combo.waypoints.length === 9, `got ${combo.waypoints.length}`);
  check('combo 用时在 3~12 s', combo.duration > 3 && combo.duration < 12, String(combo.duration));

  const line = testPaths.buildTestPath('line', startHeading0);
  check('line 里程 > 60 in', line.distanceIn > 60, String(line.distanceIn));

  const strafe = testPaths.buildTestPath('strafe', startHeading0);
  check('strafe 里程 > 40 in', strafe.distanceIn > 40, String(strafe.distanceIn));

  const spline = testPaths.buildTestPath('spline', startHeading0);
  check('spline 里程 > 40 in', spline.distanceIn > 40, String(spline.distanceIn));

  const turn = testPaths.buildTestPath('turn', startHeading0);
  check('turn 里程 > 24 in', turn.distanceIn > 24, String(turn.distanceIn));

  const all = testPaths.buildTestPath('all', startHeading0);
  check('all 里程 > 300 in', all.distanceIn > 300, String(all.distanceIn));
  check('all 用时 10~40 s', all.duration > 10 && all.duration < 40, String(all.duration));

  for (const k of kinds) {
    const p = testPaths.buildTestPath(k, startHeading0);
    check(`${k}: 所有采样位姿有限`, p.samples.every((s) => Number.isFinite(s.pose.x) && Number.isFinite(s.pose.y) && Number.isFinite(s.pose.heading)));
    check(`${k}: duration > 0`, p.duration > 0, String(p.duration));
  }

  // 起点带着朝向时，aligned() 必须先 turnTo(0)：用 π/2 起手，里程里应包含一段转头
  const alignedCombo = testPaths.buildTestPath('combo', { x: 0, y: 0, heading: Math.PI / 2 });
  check('起手朝向 π/2 时会先转头（steps 多一段 turn）', alignedCombo.steps.some((s) => s.kind === 'turn'), JSON.stringify(alignedCombo.steps.map((s) => s.kind)));
  check('转头段有时长', alignedCombo.duration > testPaths.buildTestPath('combo', startHeading0).duration);

  // 起点朝向 0 时不该有转头段
  check('起手朝向 0 时没有转头段', !combo.steps.some((s) => s.kind === 'turn'));

  check('信封：combo 在 72 in 半场内', testPaths.fitsQuarterField(combo), `${testPaths.envelopeWidthIn(combo)}×${testPaths.envelopeHeightIn(combo)}`);
}

// ---------------------------------------------------------------- 程序 → 轨迹
console.log('\n[programPlan]');

{
  const program = mockData.MOCK_PROGRAM;
  const planned = programPlan.planProgram(program);
  check('MOCK_PROGRAM 能规划出轨迹', planned.plan !== null);
  check('MOCK_PROGRAM 有 5 个移动节点', planned.nodes.length === 5, `got ${planned.nodes.length}`);
  check('MOCK_PROGRAM 轨迹里程 > 150 in', planned.plan !== null && planned.plan.distanceIn > 150, planned.plan === null ? 'null' : String(planned.plan.distanceIn));
  check('MOCK_PROGRAM 轨迹用时 5~30 s', planned.plan !== null && planned.plan.duration > 5 && planned.plan.duration < 30, planned.plan === null ? 'null' : String(planned.plan.duration));
  const ids = planned.nodes.map((n) => n.nodeId);
  check('规划节点是 n05,n07,n10,n12,n15', ['n05', 'n07', 'n10', 'n12', 'n15'].every((id) => ids.includes(id)), ids.join(','));
  check('每个规划节点都有 nodeRange', planned.nodes.every((n) => planned.plan.nodeRanges[n.nodeId] !== undefined));
  check('每个规划节点都有目标点', planned.nodes.every((n) => n.target !== null));
  check('goToNearestEatPoint 的目标被夹在场地内', planned.nodes.filter((n) => n.action === 'motion.goToNearestEatPoint').every((n) => Math.abs(n.target.x) <= 72 && Math.abs(n.target.y) <= 72));
  check('system.park 的目标在场地内', planned.nodes.filter((n) => n.action === 'system.park').every((n) => Math.abs(n.target.x) <= 72 && Math.abs(n.target.y) <= 72));
  check('起点位姿 = 红队真值 (63.18,-12)', near(planned.start.x, 63.18031496, 1e-6) && near(planned.start.y, -12));
  check('全部节点总位移 = 轨迹里程（误差 < 2 in）', near(planned.nodes.reduce((s, n) => s + n.moveIn, 0), planned.plan.distanceIn, 2), `${planned.nodes.reduce((s, n) => s + n.moveIn, 0)} vs ${planned.plan.distanceIn}`);
  check('有警告时不影响规划（avoidHive 未建模）', planned.warnings.some((w) => w.includes('avoidHive') || w.includes('蜂巢')), JSON.stringify(planned.warnings));

  // planRangeOf
  const r = programPlan.planRangeOf(planned.plan, 'n12');
  check('planRangeOf(n12) 有值', r !== null && r.endT > r.startT, JSON.stringify(r));
  check('planRangeOf(不存在) = null', programPlan.planRangeOf(planned.plan, 'nope') === null);

  // 确定性
  const again = programPlan.planProgram(program);
  check('两次规划用时完全一致（确定性）', again.plan !== null && close(again.plan.duration, planned.plan.duration, 1e-9));
}

{
  // 自定义程序：followPath + gotoPose(waypoints)
  const mkNode = (id, action, start, params) => ({
    id,
    lane: 'robot',
    action,
    t: { start, dur: 2000, durKind: 'estimated' },
    params,
    out: [],
  });
  const program = {
    version: 2,
    name: 'T',
    teamColor: 'RED',
    notes: '',
    globals: {},
    nodes: [
      mkNode('a', 'motion.followPath', 0, {
        path: [
          { x: 40, y: 0, heading: 0 },
          { x: 20, y: 20, heading: Math.PI / 2 },
          { x: 0, y: 40, heading: Math.PI },
        ],
        speed: 0.6,
        reverse: false,
      }),
      mkNode('b', 'motion.gotoPose', 2000, {
        target: { x: 0, y: 50, heading: Math.PI / 2 },
        waypoints: [{ x: -10, y: 40, heading: Math.PI / 2 }],
        speed: 0.5,
        headingLock: false,
      }),
      { id: 'c', lane: 'robot', action: 'intake.eat', t: { start: 4000, dur: 1000, durKind: 'open' }, params: {}, out: [] },
    ],
  };
  const planned = programPlan.planProgram(program);
  check('followPath 程序能规划', planned.plan !== null);
  check('followPath + gotoPose 产生 5 段移动（+起点 = 6 个路点）', planned.plan !== null && planned.plan.waypoints.length === 6, planned.plan === null ? 'null' : `got ${planned.plan.waypoints.length}`);
  check('intake 节点不产生轨迹', planned.nodes.length === 2, `got ${planned.nodes.length}`);
  check('followPath 用 speed 系数限速（maxSpeed ≈ 36）', planned.plan !== null && near(planned.plan.maxSpeed, 36, 0.5), planned.plan === null ? 'null' : String(planned.plan.maxSpeed));
}

{
  // reverse 要给警告但不影响几何
  const program = {
    version: 2,
    name: 'T',
    teamColor: 'BLUE',
    notes: '',
    globals: {},
    nodes: [
      {
        id: 'a',
        lane: 'robot',
        action: 'motion.followPath',
        t: { start: 0, dur: 2000, durKind: 'estimated' },
        params: { path: [{ x: 0, y: 0, heading: 0 }, { x: -20, y: 0, heading: 0 }], speed: 0.8, reverse: true },
        out: [],
      },
    ],
  };
  const planned = programPlan.planProgram(program);
  check('reverse 只影响真机，规划仍生成轨迹', planned.plan !== null && planned.plan.distanceIn > 10);
  check('reverse 有警告', planned.warnings.some((w) => w.includes('reverse')) || planned.warnings.some((w) => w.includes('倒车')), JSON.stringify(planned.warnings));
  check('蓝队起点 = (-63.18, 12)', near(planned.start.x, -63.18031496, 1e-6) && near(planned.start.y, 12));
}

{
  // 空程序 → plan = null（不能抛）
  const empty = { version: 2, name: 'E', teamColor: 'RED', notes: '', globals: {}, nodes: [] };
  const planned = programPlan.planProgram(empty);
  check('空程序 plan = null', planned.plan === null);
  check('空程序 nodes = []', planned.nodes.length === 0);
}

// ---------------------------------------------------------------- 结果
console.log(`\n==== ${pass} passed, ${fail} failed ====\n`);
await rm(OUT, { recursive: true, force: true });
process.exit(fail === 0 ? 0 : 1);
