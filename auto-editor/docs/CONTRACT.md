# 接口契约 v1（自动阶段编辑器）

> **这是所有子模块的唯一真相源。** 机器人端（Java）与前端（TS）都按此实现。
> 已拍板决策：**Q1 = 方案 A**（静态资产挂 8080 `/auto`，数据走 8081 原生 WebSocket namespace `auto-editor`）；
> **Q2 = JSON IR 为运行时真相源 + Java 打印器为固化出口**；**Q7 = 队友位姿为推定值（UI 必须标注）**。

---

## 1. AutoProgram IR

单文件，Gson 序列化，落盘 `getSettingsFile("auto_program.json")`。

```jsonc
{
  "version": 1,
  "name": "DemoRed",
  "teamColor": "RED",              // RED | BLUE
  "notes": "",
  "globals": {                      // 可选，映射回 OpMode 的 public static
    "START_SHOTS": 4,
    "AREA_CYCLE_MODE": 0,
    "SECOND_CYCLE_FIRST_AREA": false
  },
  "nodes": [ /* ProgramNode[]，见下 */ ],
  "allyZones": [ /* AllyZoneRecipe[]，见 §5 */ ]
}
```

### 1.1 ProgramNode

```jsonc
{
  "id": "n1",                       // 唯一，如 "n1"
  "lane": "robot",                  // robot | path | ally
  "action": "shoot.autoAim",        // ActionSpec.id
  "t": { "start": 0, "dur": 2500, "durKind": "fixed" },  // 名义时刻，毫秒
  "params": { "shots": 4 },         // 按 ActionSpec.params 解析；值可为字面量或表达式字符串
  "out": [                          // 出边；无出边 = 终止
    { "to": "n2", "kind": "onDone" },
    { "to": "n3", "kind": "timeout", "ms": 5000, "guard": null },
    { "to": "n1", "kind": "gate", "guard": "shots >= 4" }
  ]
}
```

- `durKind`: `fixed`（ActionSpec 声明 FIXED）/ `estimated`（预算）/ `open`（条件驱动，右边界不定）。
- **边语义**：`onDone`（action 返回 false）/ `timeout`（节点投递后满 `ms`）/ `gate`（`guard` 表达式为真）。**OR 语义**，任一成立即跳转。`onDone` 是隐式的默认边；若显式写出则覆盖。
- `lane`: `robot` 可执行；`path` 与 `ally` 不执行（`path` 提供意图参数，`ally` 只读展示）。

### 1.2 表达式文法（受限，仅用于 `guard` 与参数关联）

```
expr    := term (('+'|'-') term)*
term    := unary (('*'|'/'|'%') unary)*
unary   := '-' unary | primary
primary := number | ident | ident '.' ident | func '(' args ')' | '(' expr ')' | '@' ident
ident   := [A-Za-z_][A-Za-z0-9_]*
func    := min | max | abs | clamp | round | deg | rad
```
`@prev` 表示上一节点的输出快照。可用信号名见 §4.3 的 `signals`。

---

## 2. ActionSpec / Registry

机器人端 `AutoActionRegistry` 是真相源；导出为 JSON 供前端渲染调色板。**前端不得硬编码 action 列表。**

```jsonc
{
  "version": 1,
  "generatedAt": "2026-12-12T00:00:00+08:00",
  "categories": [
    { "id": "shoot",  "name": "发射", "color": "#ef4444" },
    { "id": "motion", "name": "移动", "color": "#3b82f6" },
    { "id": "intake", "name": "集球", "color": "#22c55e" },
    { "id": "system", "name": "系统", "color": "#a855f7" }
  ],
  "actions": [
    {
      "id": "shoot.autoAim",
      "name": "自动瞄准并发射",
      "category": "shoot",
      "impl": "org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.AutoAimAction",
      "doc": "瞄准 + 发射，依赖 Turret 就绪判据。",
      "duration": { "kind": "open", "estimateMs": 2500, "timeoutMs": 5000 },
      "params": [
        { "key": "preload", "label": "预加载", "type": "bool", "default": true, "group": "main" },
        { "key": "leadMs",  "label": "前摇",  "type": "number", "default": 0, "unit": "ms", "min": 0, "max": 3000, "group": "timing" },
        { "key": "settleMs","label": "后摇",  "type": "number", "default": 200, "unit": "ms", "group": "timing" }
      ],
      "signals": [],
      "reads": ["pose"],
      "writes": ["turret"]
    }
  ]
}
```

### 2.1 参数类型

| type | 值形状 | UI 控件 |
|---|---|---|
| `number` | `123.5` | 数字输入 + 滑块（有 min/max 时） |
| `bool` | `true` | 开关 |
| `enum` | `"FIRST"` | 下拉；需 `options:[{value,label}]` |
| `pose` | `{"x":0,"y":0,"heading":0}` | 三个数字；也可点 Field 取点 |
| `poseList` | `[{"x":..,"y":..,"heading":..}]` | 列表编辑 |
| `teamColor` | `"RED"` | 继承程序设置（不可改，只显示） |
| `int` | `3` | 整数输入 |
| `expression` | `"@prev.x + 1"` | 文本框 + 校验 |

**参数关联**：任意 `number`/`int`/`pose` 参数的值可以写成以 `=` 开头的表达式字符串（如 `"=@prev.shots - 1"`）。求值器按 §1.2 文法解析；失败时前端高亮 `error`。

### 2.2 时长模型

| kind | 含义 | 时间轴画法 |
|---|---|---|
| `fixed` | 固定 `estimateMs` | 实心块，边界可拖 |
| `estimated` | 预算（`estimateMs` 由离线算得） | 实心块 + 「预算」角标 |
| `open` | 条件驱动，只有 `timeoutMs` | 斜纹块，右边界虚线，宽度 = `estimateMs` |

---

## 3. WebSocket 协议（namespace `auto-editor`，端口 8081）

> **消息体统一为 JSON 字符串**，放在 `FtcWebSocketMessage` 的 payload 里（SDK 会自动 Base64，两端不用管）。
> 每条消息都有 `type`；请求可带 `rid`（字符串），响应原样回带。

### 3.1 C → R

| type | payload | 说明 |
|---|---|---|
| `hello` | `{}` | 握手；R 回 `welcome` |
| `registry.get` | `{}` | 取 ActionSpec 注册表 |
| `program.list` | `{}` | 列出已保存程序名 |
| `program.load` | `{name}` | 读程序 |
| `program.save` | `{name, program}` | 写程序 + `sync()` |
| `program.delete` | `{name}` | 删 |
| `program.exportJava` | `{program}` | 返回生成的 Java 源码字符串 |
| `program.run` | `{name}` | 置为主程序（下一局自动 init 生效） |
| `calib.start` | `{}` | 开始采样 |
| `calib.stop` | `{}` | 停止 |
| `calib.export` | `{name}` | 导出 `poses` 数组 |
| `sim.tick` | `{ms}` | **仅 demo 服务用**，跳到指定时刻 |

### 3.2 R → C

| type | payload |
|---|---|
| `welcome` | `{robot:"biobuzz", version, proto:1, hasProgram:bool}` |
| `registry` | ActionSpec JSON（§2） |
| `program.list` | `{names:[string]}` |
| `program.loaded` | `{name, program}` |
| `program.saved` | `{name, ok:true}` |
| `program.java` | `{source}` |
| `error` | `{rid?, message}` |
| `telemetry` | 见 §4 |
| `trace.data` | `{programHash, samples:[{ms,x,y,heading,nodeId}]}` |
| `calib.status` | `{recording:bool, samples:int, elapsedMs}` |
| `calib.result` | `{poses:[{x,y,heading}]}` |

---

## 4. 遥测（标准键 + 实时帧）

### 4.1 标准键（`AutoTelemetryPublisher` 写入，`auto.` 前缀）

| 键 | 类型 | 含义 |
|---|---|---|
| `auto.state` | String | 状态机枚举名 |
| `auto.node.id` | String | 当前 IR 节点 id |
| `auto.elapsed(ms)` | long | 已用毫秒 |
| `auto.remaining(ms)` | long | 剩余毫秒 |
| `auto.shots` | String | `fired/target` |
| `auto.cycles` | int | 完成循环数 |
| `auto.gate` | String | 当前等待条件及真假 |
| `auto.inForbidden` | bool | 是否在盟友活动区 |
| `auto.zones` | String | `AutoParams.activeZoneNames(...)` |
| `auto.queue` | String | ActionRunner 待执行队列 |

### 4.2 WS 实时帧（20Hz）

```jsonc
{
  "type": "telemetry",
  "ms": 12500,
  "x": 24.0, "y": -40.0, "heading": 1.57,       // 英寸 / 弧度
  "state": "TO_EAT_POINT",
  "nodeId": "n3",
  "shots": "2/4",
  "cycles": 1,
  "inForbidden": false,
  "zones": "ally1, ally2",
  "queue": "n4,n5",
  "remainingMs": 17500,
  "trail": [[24.0,-40.0],[24.2,-39.8]]            // 近 3s 抽稀轨迹（可选，用于前端即时画）
}
```

### 4.3 语义约定

- 坐标系：**英寸**，原点场地中心，x 向右、y 向上（与 `FTC_Format.md` 绝对坐标系一致），heading 弧度逆时针为正。
- 队友位姿**不可得**。前端只能用 `allyZones` + 时间窗插值出「推定位姿」，**UI 必须带「推定」前缀**。
- 拖动时间轴 = **回放已录制 trace**，不是仿真推演。

---

## 5. AllyZoneRecipe（队友泳道数据）

机器人端 `AutoParams.AllyZone(name, startMs, endMs, area)` 的编辑器投影。

```jsonc
{
  "id": 1,
  "name": "ally1",
  "startMs": 0,
  "endMs": 6000,
  "poly": [[-24,-25],[24,-25],[24,-1],[-24,-1]],   // 红队视角矩形，蓝队自动中心对称
  "color": "#f59e0b"
}
```

- 时间基准：**相对自动阶段 START 的毫秒数**，与 `ElapsedTime matchTime` 同基准；总时长 `HypParams.AUTONOMOUS_DURATION_MS = 30000`。
- 本条泳道既是「队友行动展示」也是「防撞禁区」，**一份数据两处用**。

---

## 6. 目录 / 包约定

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── Auto/AutoEditor/
│   ├── AutoProgram.java          IR 数据类
│   ├── ProgramNode.java
│   ├── Edge.java
│   ├── AllyZoneRecipe.java
│   ├── ActionSpec.java
│   ├── ParsedParams.java
│   ├── Expr.java                 表达式求值（§1.2）
│   ├── AutoActionRegistry.java   注册表（唯一真相源）
│   ├── AutoProgramOpMode.java    解释执行 OpMode
│   ├── JavaPrinter.java          IR → Java 源码
│   └── Server/
│       ├── AutoEditorNamespaceHandler.java
│       ├── AutoEditorAttachment.java   @WebHandlerRegistrar
│       ├── ProgramStore.java           settings 文件读写
│       └── TraceRecorder.java
├── utility/
│   ├── AutoTelemetryPublisher.java   （纯读+拼串，合规）
│   └── PoseRecorder.java             （纯采样+抽稀，合规）
└── OpModes/Tuning/AutoCalibOpMode.java
```

**规范红线**：`utility/` 下不得依赖 `Controllers`（见 `FTC_Format.md` 架构规范）。所以 `AutoTelemetryPublisher` / `PoseRecorder` 只接收 `Pose2d` 与 `Telemetry` 参数，不 import 任何 Controller。

前端：

```
auto-editor/web/
├── src/
│   ├── main.tsx
│   ├── App.tsx
│   ├── model/          IR 类型 + 表达式求值（TS 版，与 §1.2 同文法）
│   ├── transport/      WS 客户端 + MockTransport（无机器人时演示）
│   ├── components/
│   │   ├── Timeline/   泳道图 + 拖拽 + 连线
│   │   ├── Palette/    action 调色板
│   │   ├── Inspector/  参数面板
│   │   ├── Field/      场地渲染（拷 dashboard-client 的 Field.js 逻辑）
│   │   ├── Status/     状态机实时视图
│   │   └── Calib/      标定器
│   └── store/          reducer/store（可用 useReducer，不强上 redux）
└── public/
```

**前端必须能在没有机器人的情况下演示**（`MockTransport`：内置示例 registry + 内置 IR + 模拟 trace 播放），这是「做出效果给用户看」的硬要求。
