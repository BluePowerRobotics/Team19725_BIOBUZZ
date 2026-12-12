package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server.AutoEditorNamespaceHandler;
import org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server.ProgramStore;
import org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server.TraceRecorder;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.GoToStopPose;
import org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions.ParkInZoneAction;
import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.Parameter.AutoParams;
import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.firstinspires.ftc.teamcode.utility.ActionRunner;
import org.firstinspires.ftc.teamcode.utility.AutoTelemetryPublisher;
import org.firstinspires.ftc.teamcode.utility.EatPointTracker;
import org.firstinspires.ftc.teamcode.utility.RobotStateStore;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * CONTRACT §6 的解释执行器：读 {@code auto_program.json}，按 IR 跑一遍 autonomous。
 *
 * <p>三条边（§1.1）的语义是 <b>OR</b>：</p>
 * <ul>
 *   <li>{@code onDone} —— {@code ActionRunner} 空闲（action 返回 {@code false}）即触发；
 *       节点没有显式 {@code onDone} 边时默认连到列表里的下一个可执行节点。</li>
 *   <li>{@code timeout} —— 从本节点投递时刻起算，超过 {@code ms} 触发。</li>
 *   <li>{@code gate} —— {@code guard} 表达式为真时触发。</li>
 * </ul>
 *
 * <p><b>每次投递都新建 action 实例</b>：{@code ActionRunner.add()} 用
 * {@code pendingActions.contains(action)} 去重，复用同一实例会被静默跳过（README R7）。</p>
 *
 * <p>WebSocket 请求（{@link AutoEditorNamespaceHandler}）由本类在主循环里排空，绝不从
 * WebSocket 线程碰硬件（README R2）。</p>
 */
@Config
@Autonomous(name = "AutoProgram", group = "AutoEditor")
public class AutoProgramOpMode extends LinearOpMode {

    private static final String TAG = "AutoProgramOpMode";

    /** 每帧最多处理的 WS 请求数，避免一次刷屏饿死控制循环。 */
    private static final int MAX_REQUESTS_PER_FRAME = 8;
    /** 实时遥测帧周期（CONTRACT §4.2 的 20Hz）。 */
    private static final long FRAME_PERIOD_MS = 50L;
    /** 状态转移总次数上限，防止 IR 里成环导致死循环。 */
    private static final int MAX_TRANSITIONS = 20000;

    // ==================== 执行器状态 ====================

    /** CONTRACT §4.1 的 {@code auto.state} 取值。 */
    private enum State {
        INIT, RUNNING, WAIT_GATE, ESCAPE_ZONE, PARKING, DONE, ERROR
    }

    private TeamColor teamColor = TeamColor.RED;
    private Pose2d startPose = HypParams.startPoseRed;

    private Telemetry telemetry;
    private ActionRunner actionRunner;
    private Chassis chassis;
    private MecanumDrive drive;
    private Sweeper sweeper;
    private Turret turret;
    private ElapsedTime matchTime;

    private AutoTelemetryPublisher publisher;
    private TraceRecorder traceRecorder;

    private AutoProgram program;
    private AutoActionRegistry registry;
    private AutoContext context;

    private State state = State.INIT;

    /** 当前节点在 {@link #nodes} 里的下标；{@code -1} = 还没开始。 */
    private int currentIndex = -1;
    /** 当前节点是否已经投递过 action。 */
    private boolean dispatched;
    /** 当前节点的投递时刻（ms）。 */
    private long nodeStartMs;

    private boolean parkScheduled;
    private boolean zoneEscapeActive;
    private int transitions;
    private int shotsFired;
    private int cyclesDone;
    private int shotsTarget = 4;
    private String gateText = "";
    private String lastError = "";

    /** 上一节点的输出快照，供 {@code @prev.<name>} 引用。 */
    private Map<String, Double> prevSignals = new LinkedHashMap<String, Double>();

    /** 可执行节点（robot lane 且有 action）的快照，下标与 IR 解耦。 */
    private final List<ProgramNode> nodes = new ArrayList<ProgramNode>();

    private long lastFrameMs = Long.MIN_VALUE;

    // ==================== 生命周期 ====================

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // ---- 读程序（读不到就空跑，不崩）----
        program = ProgramStore.loadMain();
        if (program == null) {
            program = new AutoProgram("untitled");
            lastError = "未找到 auto_program.json，使用空程序";
            RobotLog.ww(TAG, lastError);
        }
        teamColor = ParsedParams.parseTeamColor(program.teamColor, "RED");
        startPose = teamColor == TeamColor.BLUE ? HypParams.startPoseBlue : HypParams.startPoseRed;
        shotsTarget = program.globalInt("START_SHOTS", 4);

        // ---- 硬件初始化：照抄 AutoRed 的顺序 ----
        // 注意：Chassis 构造函数内部会调 RobotPosition.RobotPositioninit(...)，
        // 这里不要再调一次，否则会重建实例并重复启动 Limelight 轮询。
        actionRunner = new ActionRunner();
        chassis = new Chassis(hardwareMap, teamColor, actionRunner, telemetry, startPose);
        drive = RobotPosition.getInstance().getDrive();
        sweeper = new Sweeper(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, telemetry);

        publisher = new AutoTelemetryPublisher(telemetry);
        traceRecorder = new TraceRecorder();

        registry = AutoActionRegistry.getInstance();
        context = AutoActionRegistry.context();
        context.hardwareMap(hardwareMap)
                .teamColor(teamColor)
                .sweeper(sweeper)
                .turret(turret)
                .actionRunner(actionRunner)
                .telemetry(telemetry)
                .chassis(chassis)
                .matchTime(matchTime = new ElapsedTime())
                .durationMs(HypParams.AUTONOMOUS_DURATION_MS)
                .program(program);
        AutoActionRegistry.setContext(context);

        rebuildNodeList();
        state = State.INIT;

        // ---- WS 执行器挂载 ----
        AutoEditorNamespaceHandler ws = AutoEditorNamespaceHandler.getInstance();
        ws.setExecutor(new AutoEditorNamespaceHandler.Executor() {
            @Override
            public void handle(AutoEditorNamespaceHandler.Request request) {
                handleRequest(request);
            }

            @Override
            public boolean hasProgram() {
                return program != null && !program.isEmpty();
            }
        });

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Program", program.name);
        telemetry.addData("Nodes", nodes.size());
        telemetry.addData("Team", teamColor);
        if (!lastError.isEmpty()) {
            telemetry.addData("Warning", lastError);
        }
        telemetry.update();

        // ---- INIT 阶段也要伺候网页 ----
        // 原来这里直接 waitForStart()，而 drainWebSocketRequests() 只在下面的比赛主循环里调。
        // 结果：网页在 INIT 期间发出的「设为主程序 / 运行 / 另存」全部堆在队列里，
        // 直到按 ▶ 才被一次性执行 —— 用户看到的现象是"网页点了没反应"。
        // 改成自己轮询 opModeInInit()，每帧把请求消化掉。
        ElapsedTime initTelemTimer = new ElapsedTime();
        while (opModeInInit()) {
            drainWebSocketRequests();
            if (initTelemTimer.milliseconds() >= FRAME_PERIOD_MS) {
                initTelemTimer.reset();
                telemetry.update();
            }
        }

        RobotStateStore.clear();
        EatPointTracker.clear();
        matchTime = new ElapsedTime();
        context.matchTime(matchTime);

        currentIndex = nodes.isEmpty() ? 0 : 0;
        dispatched = false;
        nodeStartMs = 0L;
        parkScheduled = false;
        zoneEscapeActive = false;
        transitions = 0;
        state = nodes.isEmpty() ? State.DONE : State.RUNNING;

        traceRecorder.clear();
        traceRecorder.programHash(Integer.toHexString(
                (program.name + ":" + program.nodeCount() + ":" + program.teamColor).hashCode()));
        traceRecorder.start();

        while (opModeIsActive()) {
            RobotPosition.getInstance().update();

            long matchMs = (long) matchTime.milliseconds();
            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;

            drainWebSocketRequests();

            // ---- 兜底：剩余时间不足时强制停泊（README R6）----
            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {
                startParking();
            }

            // ---- 盟友禁区脱困 ----
            Pose2d pose = RobotPosition.getInstance().getPose2d();
            AutoParams.AllyZone conflict = parkScheduled || !AutoParams.useAllyZones
                    ? null : AutoParams.firstConflictingZone(teamColor, pose, matchMs);
            if (conflict != null && !zoneEscapeActive) {
                zoneEscapeActive = true;
                actionRunner.clear();
                dispatched = false;
                actionRunner.add(new GoToStopPose(drive,
                        AutoParams.nearestSafePose(teamColor, pose, matchMs)));
                state = State.ESCAPE_ZONE;
            } else if (conflict == null && zoneEscapeActive && !parkScheduled) {
                zoneEscapeActive = false;
                dispatched = false;
                state = State.RUNNING;
            }

            // ---- 状态机 ----
            if (!parkScheduled && !zoneEscapeActive) {
                stepStateMachine(matchMs);
            }

            actionRunner.update();

            // ---- 遥测 ----
            String nodeId = currentIndex >= 0 && currentIndex < nodes.size()
                    ? nodes.get(currentIndex).id : "";
            publisher.state(state.name())
                    .nodeId(nodeId)
                    .elapsed(matchMs)
                    .remaining(remainingMs)
                    .shots(shotsFired, shotsTarget)
                    .cycles(cyclesDone)
                    .gate(gateText)
                    .inForbidden(conflict != null)
                    .zones(joinNames(AutoParams.activeZoneNames(teamColor, matchMs)))
                    .queue(queueText())
                    .publish();

            traceRecorder.sample(matchMs, pose, nodeId);

            if (matchMs - lastFrameMs >= FRAME_PERIOD_MS) {
                lastFrameMs = matchMs;
                broadcastTelemetry(matchMs, pose);
            }

            turret.setTelemetry();
            telemetry.update();

            if (state == State.DONE) {
                break;
            }
        }

        shutdown();
    }

    // ==================== 状态机 ====================

    /** 每帧推进一步：先投递，再判边。 */
    private void stepStateMachine(long matchMs) {
        if (currentIndex >= nodes.size()) {
            state = State.DONE;
            return;
        }
        if (currentIndex < 0) {
            currentIndex = 0;
            dispatched = false;
        }

        if (!dispatched) {
            dispatch(currentIndex, matchMs);
            return;
        }

        int next = evaluateEdges(currentIndex, matchMs);
        if (next < 0) {
            return;
        }
        if (next == currentIndex) {
            // 自环：重投一次，但记一次转移，靠 MAX_TRANSITIONS 兜底
            prevSignals = signals(matchMs);
            dispatched = false;
        } else {
            prevSignals = signals(matchMs);
            currentIndex = next;
            dispatched = false;
            context.nodeIndex(currentIndex);
        }
        transitions++;
        if (transitions > MAX_TRANSITIONS) {
            state = State.ERROR;
            lastError = "状态转移次数超过上限，IR 里可能有环";
            RobotLog.ee(TAG, lastError);
        }
    }

    /**
     * 投递第 index 个节点。<b>每次都新建 action 实例</b>（README R7）。
     */
    private void dispatch(int index, long matchMs) {
        dispatched = true;
        nodeStartMs = matchMs;
        context.nodeIndex(index);

        ProgramNode node = nodes.get(index);
        ActionSpec spec = registry.get(node.action);
        if (spec == null) {
            lastError = "未注册的 action: " + node.action;
            RobotLog.ww(TAG, lastError);
            return;
        }
        Map<String, Double> signals = signals(matchMs);
        ParsedParams params = ParsedParams.of(spec, node.params, signals,
                previousSignals(), teamColor.name());
        List<String> missing = params.missingRequired();
        if (!missing.isEmpty()) {
            lastError = "节点 " + node.id + " 缺参数: " + missing;
            RobotLog.ww(TAG, lastError);
        }
        com.acmerobotics.roadrunner.Action action = registry.instantiate(node.action, params);
        if (action == null) {
            lastError = "构造 action 失败: " + node.action;
            RobotLog.ww(TAG, lastError);
            return;
        }
        actionRunner.add(action);
        if ("shoot.autoCycle".equals(node.action)) {
            cyclesDone++;
        }
        // system.cycleEnd：手写循环（AutoRed 那种拆成四个节点的写法）靠这个节点计轮次，
        // 否则 gate 边 cycles >= N 永远不成立，程序会一直循环到 30 秒兜底停车。
        if ("system.cycleEnd".equals(node.action)) {
            cyclesDone++;
        }
        if ("shoot.autoAim".equals(node.action)) {
            shotsFired = Math.min(shotsTarget, shotsFired + 1);
        }
    }

    /**
     * 判三条边，返回目标节点下标；没有边成立返回 {@code -1}。
     *
     * <p>OR 语义，但按 {@code gate → timeout → onDone} 的顺序检查：
     * gate 是用户显式写的条件，最该被尊重；onDone 兜底。</p>
     */
    private int evaluateEdges(int index, long matchMs) {
        ProgramNode node = nodes.get(index);
        long elapsed = matchMs - nodeStartMs;

        // gate
        List<Edge> gates = edgesOfKind(node, Edge.Kind.GATE);
        StringBuilder gateBuilder = new StringBuilder();
        for (int i = 0; i < gates.size(); i++) {
            Edge edge = gates.get(i);
            boolean ok = evalGuard(edge.guard, matchMs);
            if (gateBuilder.length() > 0) {
                gateBuilder.append(' ');
            }
            gateBuilder.append(edge.guard).append('=').append(ok);
            if (ok) {
                gateText = gateBuilder.toString();
                int target = indexOfNodeId(edge.to);
                return target >= 0 ? target : nodes.size();
            }
        }
        gateText = gateBuilder.length() == 0 ? "" : gateBuilder.toString();
        if (gates.isEmpty()) {
            state = state == State.WAIT_GATE ? State.RUNNING : state;
        }

        // timeout
        List<Edge> timeouts = edgesOfKind(node, Edge.Kind.TIMEOUT);
        for (int i = 0; i < timeouts.size(); i++) {
            Edge edge = timeouts.get(i);
            if (edge.ms > 0 && elapsed >= edge.ms) {
                int target = indexOfNodeId(edge.to);
                return target >= 0 ? target : nodes.size();
            }
        }

        // onDone（显式边优先，否则隐式下一个）
        if (!actionRunner.isBusy()) {
            List<Edge> onDone = edgesOfKind(node, Edge.Kind.ON_DONE);
            if (!onDone.isEmpty()) {
                int target = indexOfNodeId(onDone.get(0).to);
                return target >= 0 ? target : nodes.size();
            }
            return index + 1;
        }
        return -1;
    }

    private void startParking() {
        actionRunner.clear();
        dispatched = true;
        parkScheduled = true;
        state = State.PARKING;
        actionRunner.add(new ParkInZoneAction(drive, teamColor, matchTime,
                HypParams.AUTONOMOUS_DURATION_MS, HypParams.PARK_TIME_THRESHOLD_MS));
    }

    private void shutdown() {
        try {
            RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, "保存位姿失败");
        }
        traceRecorder.stop();
        publishTrace();
        if (sweeper != null) {
            sweeper.setStop();
            sweeper.update();
        }
        if (turret != null) {
            turret.stop();
        }
        if (chassis != null) {
            chassis.stop();
            chassis.update(0, 0, 0);
        }
        AutoEditorNamespaceHandler.getInstance().setExecutor(null);
    }

    // ==================== 信号与表达式 ====================

    /** 当前信号表（gate 表达式与 {@code =expr} 参数共用）。 */
    private Map<String, Double> signals(long matchMs) {
        Map<String, Double> map = new LinkedHashMap<String, Double>();
        Pose2d pose = context.pose();
        map.put("x", pose.position.x);
        map.put("y", pose.position.y);
        map.put("heading", Math.toDegrees(pose.heading.toDouble()));
        map.put("headingDeg", Math.toDegrees(pose.heading.toDouble()));
        map.put("theta", Math.toDegrees(pose.heading.toDouble()));
        map.put("ballCount", (double) context.ballCount());
        map.put("shots", (double) shotsFired);
        map.put("shotsFired", (double) shotsFired);
        map.put("shotsTarget", (double) shotsTarget);
        map.put("cycles", (double) cyclesDone);
        map.put("cyclesDone", (double) cyclesDone);
        map.put("elapsed", (double) matchMs);
        map.put("remaining", (double) (HypParams.AUTONOMOUS_DURATION_MS - matchMs));
        map.put("remainingMs", (double) (HypParams.AUTONOMOUS_DURATION_MS - matchMs));
        map.put("nodeIndex", (double) currentIndex);
        return map;
    }

    /** 上一节点的输出快照（{@code @prev.x} 用）。 */
    private Map<String, Double> previousSignals() {
        return prevSignals;
    }

    private boolean evalGuard(String guard, long matchMs) {
        if (guard == null || guard.trim().isEmpty()) {
            return false;
        }
        try {
            Expr expr = Expr.compile(guard);
            Expr.MapResolver resolver = Expr.resolver();
            resolver.putAll(signals(matchMs));
            return expr.test(resolver);
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, "gate 表达式非法: %s", guard);
            return false;
        }
    }

    // ==================== WS 请求处理（主循环线程） ====================

    private void drainWebSocketRequests() {
        AutoEditorNamespaceHandler handler = AutoEditorNamespaceHandler.getInstance();
        for (int i = 0; i < MAX_REQUESTS_PER_FRAME; i++) {
            AutoEditorNamespaceHandler.Request request = handler.poll();
            if (request == null) {
                return;
            }
            try {
                handleRequest(request);
            } catch (RuntimeException e) {
                RobotLog.ee(TAG, e, "处理 %s 失败", request.type);
                request.replyError(String.valueOf(e.getMessage()));
            }
        }
    }

    private void handleRequest(AutoEditorNamespaceHandler.Request request) {
        String type = request.type;

        if ("hello".equals(type)) {
            Json.Value welcome = Json.obj();
            welcome.put("robot", AutoEditorNamespaceHandler.ROBOT_NAME);
            welcome.put("version", (long) AutoEditorNamespaceHandler.PROTO);
            welcome.put("proto", (long) AutoEditorNamespaceHandler.PROTO);
            welcome.put("hasProgram", program != null && !program.isEmpty());
            request.reply("welcome", welcome);
            return;
        }

        if ("registry.get".equals(type)) {
            request.reply("registry", registry.toJson());
            return;
        }

        if ("program.list".equals(type)) {
            Json.Value names = Json.arr();
            List<String> list = ProgramStore.list();
            for (int i = 0; i < list.size(); i++) {
                names.add(list.get(i));
            }
            Json.Value value = Json.obj();
            value.put("names", names);
            request.reply("program.list", value);
            return;
        }

        if ("program.load".equals(type)) {
            String name = request.payload.get("name").asString(null);
            AutoProgram loaded = ProgramStore.load(name);
            if (loaded == null) {
                request.replyError("程序不存在: " + name);
                return;
            }
            program = loaded;
            rebuildNodeList();
            Json.Value value = Json.obj();
            value.put("name", name == null ? ProgramStore.MAIN_FILE : name);
            value.put("program", Json.parse(ProgramStore.toJson(program)));
            request.reply("program.loaded", value);
            return;
        }

        if ("program.save".equals(type)) {
            String name = request.payload.get("name").asString(null);
            Json.Value body = request.payload.get("program");
            if (body == null || body.isNull()) {
                request.replyError("program.save 缺少 program 字段");
                return;
            }
            AutoProgram incoming = ProgramStore.fromJson(body.toString());
            if (incoming == null) {
                request.replyError("program 不是合法的 AutoProgram");
                return;
            }
            boolean ok = ProgramStore.save(name, incoming);
            Json.Value value = Json.obj();
            value.put("name", name == null ? ProgramStore.MAIN_FILE : name);
            value.put("ok", ok);
            request.reply("program.saved", value);
            return;
        }

        if ("program.delete".equals(type)) {
            String name = request.payload.get("name").asString(null);
            boolean ok = ProgramStore.delete(name);
            if (!ok) {
                request.replyError("删除失败: " + name);
                return;
            }
            Json.Value names = Json.arr();
            List<String> list = ProgramStore.list();
            for (int i = 0; i < list.size(); i++) {
                names.add(list.get(i));
            }
            Json.Value value = Json.obj();
            value.put("names", names);
            request.reply("program.list", value);
            return;
        }

        if ("program.exportJava".equals(type)) {
            Json.Value body = request.payload.get("program");
            AutoProgram source = program;
            if (body != null && !body.isNull()) {
                AutoProgram parsed = ProgramStore.fromJson(body.toString());
                if (parsed != null) {
                    source = parsed;
                }
            }
            Json.Value value = Json.obj();
            value.put("source", JavaPrinter.print(source, registry));
            request.reply("program.java", value);
            return;
        }

        if ("program.run".equals(type)) {
            String name = request.payload.get("name").asString(null);
            if (name != null && !name.isEmpty()) {
                AutoProgram loaded = ProgramStore.load(name);
                if (loaded == null) {
                    request.replyError("程序不存在: " + name);
                    return;
                }
                program = loaded;
                rebuildNodeList();
            }
            restartProgram();
            Json.Value value = Json.obj();
            value.put("name", name == null ? ProgramStore.MAIN_FILE : name);
            value.put("program", Json.parse(ProgramStore.toJson(program)));
            request.reply("program.loaded", value);
            return;
        }

        if ("program.setMain".equals(type)) {
            String name = request.payload.get("name").asString(null);
            if (name == null || name.isEmpty()) {
                request.replyError("program.setMain 缺少 name 字段");
                return;
            }
            AutoProgram loaded = ProgramStore.load(name);
            if (loaded == null) {
                request.replyError("程序不存在: " + name);
                return;
            }
            if (!ProgramStore.saveMain(loaded)) {
                request.replyError("写主程序失败（存储不可写？）");
                return;
            }
            // 主程序换了，本局正在跑的也一并对齐，免得网页和场上不一致
            program = loaded;
            rebuildNodeList();
            Json.Value value = Json.obj();
            value.put("name", name);
            value.put("main", Boolean.TRUE);
            value.put("program", Json.parse(ProgramStore.toJson(program)));
            request.reply("program.saved", value);
            return;
        }

        if ("calib.start".equals(type) || "calib.stop".equals(type) || "calib.export".equals(type)) {
            // 标定由 AutoCalib OpMode 承载：本 OpMode 是 autonomous，赛中不允许切换硬件用途
            request.replyError("标定请运行 AutoCalib OpMode（本 OpMode 正在执行 autonomous）");
            return;
        }

        if ("sim.tick".equals(type)) {
            long ms = (long) matchTime.milliseconds();
            request.reply("telemetry",
                    Json.parse(publisher.toFrameJson(ms, context.pose())));
            return;
        }

        request.replyError("未知消息类型: " + type);
    }

    private void restartProgram() {
        actionRunner.clear();
        currentIndex = 0;
        dispatched = false;
        nodeStartMs = (long) matchTime.milliseconds();
        parkScheduled = false;
        zoneEscapeActive = false;
        transitions = 0;
        shotsFired = 0;
        cyclesDone = 0;
        state = nodes.isEmpty() ? State.DONE : State.RUNNING;
    }

    private void broadcastTelemetry(long matchMs, Pose2d pose) {
        AutoEditorNamespaceHandler handler = AutoEditorNamespaceHandler.getInstance();
        if (handler.subscriberCount() == 0) {
            return;
        }
        String frame = publisher.toFrameJson(matchMs, pose);
        // 附带 trail（最近 3s 抽稀）
        String trail = traceRecorder.trailJson();
        if (trail != null && trail.length() > 2) {
            StringBuilder builder = new StringBuilder(frame.length() + trail.length() + 16);
            builder.append(frame, 0, frame.length() - 1);
            builder.append(",\"trail\":").append(trail).append('}');
            frame = builder.toString();
        }
        handler.broadcastRaw("telemetry", frame);
    }

    private void publishTrace() {
        AutoEditorNamespaceHandler handler = AutoEditorNamespaceHandler.getInstance();
        if (handler.subscriberCount() == 0) {
            return;
        }
        handler.broadcastRaw("trace.data", traceRecorder.toJson());
    }

    // ==================== IR 辅助 ====================

    private void rebuildNodeList() {
        nodes.clear();
        if (program == null) {
            return;
        }
        for (int i = 0; i < program.nodes.size(); i++) {
            ProgramNode node = program.nodes.get(i);
            if (node != null && node.isExecutable()) {
                nodes.add(node);
            }
        }
        currentIndex = nodes.isEmpty() ? 0 : 0;
        dispatched = false;
    }

    private int indexOfNodeId(String id) {
        if (id == null) {
            return -1;
        }
        for (int i = 0; i < nodes.size(); i++) {
            if (id.equals(nodes.get(i).id)) {
                return i;
            }
        }
        return -1;
    }

    private static List<Edge> edgesOfKind(ProgramNode node, Edge.Kind kind) {
        List<Edge> result = new ArrayList<Edge>();
        if (node == null || node.out == null) {
            return result;
        }
        for (int i = 0; i < node.out.size(); i++) {
            Edge edge = node.out.get(i);
            if (edge != null && edge.kind == kind && edge.hasTarget()) {
                result.add(edge);
            }
        }
        return result;
    }

    /** 队列文本：当前节点之后还没跑的节点 id（逗号分隔）。 */
    private String queueText() {
        if (nodes.isEmpty() || currentIndex < 0 || currentIndex >= nodes.size()) {
            return "";
        }
        StringBuilder builder = new StringBuilder();
        for (int i = currentIndex; i < nodes.size(); i++) {
            if (builder.length() > 0) {
                builder.append(',');
            }
            builder.append(nodes.get(i).id);
        }
        return builder.toString();
    }

    private static String joinNames(List<String> names) {
        if (names == null || names.isEmpty()) {
            return "";
        }
        StringBuilder builder = new StringBuilder();
        for (int i = 0; i < names.size(); i++) {
            if (builder.length() > 0) {
                builder.append(", ");
            }
            builder.append(names.get(i));
        }
        return builder.toString();
    }
}
