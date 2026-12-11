package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * IR → Java 源码（CONTRACT §3.1 {@code program.exportJava}）。
 *
 * <p>产物是一个可编译的 {@code @Autonomous} 类骨架：{@code init} 里照 AutoRed 的顺序构造硬件，
 * 主循环里用 {@code switch (currentNodeIndex)} 状态机投递 action，三种边（onDone/timeout/gate）
 * 各写成一个 {@code if}。目标是「人能读懂、能拿去改」，不追求零依赖运行。</p>
 *
 * <p>生成的代码不依赖 {@link AutoActionRegistry}（那是解释器路径），而是直接 {@code new} 具体的
 * action 类，方便学生照着改参数。</p>
 */
public final class JavaPrinter {

    private final AutoProgram program;
    private final AutoActionRegistry registry;
    private final StringBuilder body = new StringBuilder(8192);

    private JavaPrinter(AutoProgram program, AutoActionRegistry registry) {
        this.program = program;
        this.registry = registry == null ? AutoActionRegistry.getInstance() : registry;
    }

    /** 打印成 Java 源码。{@code program} 为 null 时返回一段带注释的空骨架。 */
    public static String print(AutoProgram program) {
        return new JavaPrinter(program, null).build();
    }

    public static String print(AutoProgram program, AutoActionRegistry registry) {
        return new JavaPrinter(program, registry).build();
    }

    /** 类名：由程序名派生，保证是合法 Java 标识符。 */
    public static String className(AutoProgram program) {
        String base = program == null || program.name == null ? "auto_program" : program.name;
        StringBuilder builder = new StringBuilder(base.length() + 8);
        for (int i = 0; i < base.length(); i++) {
            char c = base.charAt(i);
            boolean ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
                    || (c >= '0' && c <= '9');
            builder.append(ok ? c : '_');
        }
        String name = builder.toString();
        if (name.isEmpty()) {
            name = "auto_program";
        }
        if (name.charAt(0) >= '0' && name.charAt(0) <= '9') {
            name = "Auto_" + name;
        }
        return "AutoProgram_" + name;
    }

    // ==================== 主体 ====================

    private String build() {
        String className = className(program);
        String teamColor = program == null || program.teamColor == null
                ? "RED" : program.teamColor.toUpperCase(java.util.Locale.US);
        if (!"BLUE".equals(teamColor)) {
            teamColor = "RED";
        }

        body.setLength(0);
        body.append("package org.firstinspires.ftc.teamcode.Auto.AutoEditor.Generated;\n");
        body.append('\n');
        body.append("// 由 AutoEditor 的 JavaPrinter 生成 —— 不要手改生成块，改 IR 后重新导出。\n");
        body.append("// 程序名: ").append(program == null ? "untitled" : program.name).append('\n');
        body.append("// 队色: ").append(teamColor).append('\n');
        if (program != null && program.notes != null && !program.notes.isEmpty()) {
            body.append("// 备注: ").append(program.notes.replace('\n', ' ')).append('\n');
        }
        body.append('\n');
        appendImports();
        body.append('\n');
        body.append("@Autonomous(name = \"").append(className)
                .append("\", group = \"AutoEditor\")\n");
        body.append("public class ").append(className).append(" extends LinearOpMode {\n");
        body.append('\n');
        appendFields(teamColor);
        body.append('\n');
        appendRunOpMode(teamColor);
        body.append('\n');
        appendDispatchMethod();
        body.append('\n');
        appendHelpers();
        body.append("}\n");
        return body.toString();
    }

    private void appendImports() {
        body.append("import com.acmerobotics.dashboard.FtcDashboard;\n");
        body.append("import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;\n");
        body.append("import com.acmerobotics.roadrunner.Pose2d;\n");
        body.append("import com.qualcomm.robotcore.eventloop.opmode.Autonomous;\n");
        body.append("import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;\n");
        body.append("import com.qualcomm.robotcore.util.ElapsedTime;\n");
        body.append('\n');
        body.append("import org.firstinspires.ftc.robotcore.external.Telemetry;\n");
        body.append("import org.firstinspires.ftc.teamcode.Controllers.Chassis.Chassis;\n");
        body.append("import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;\n");
        body.append("import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;\n");
        body.append("import org.firstinspires.ftc.teamcode.Parameter.HypParams;\n");
        body.append("import org.firstinspires.ftc.teamcode.Parameter.TeamColor;\n");
        body.append("import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;\n");
        body.append("import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;\n");
        body.append("import org.firstinspires.ftc.teamcode.utility.ActionRunner;\n");
        body.append("import org.firstinspires.ftc.teamcode.utility.AutoTelemetryPublisher;\n");
        body.append("import org.firstinspires.ftc.teamcode.utility.EatPointTracker;\n");
        body.append("import org.firstinspires.ftc.teamcode.utility.RobotStateStore;\n");
        body.append('\n');
        // 生成代码用到的 action 类
        List<String> impls = collectImplSimpleNames();
        for (int i = 0; i < impls.size(); i++) {
            body.append("import ").append(impls.get(i)).append(";\n");
        }
    }

    /** 收集 IR 里实际用到的 action 对应的 impl 全名（去重、排序）。 */
    private List<String> collectImplSimpleNames() {
        List<String> result = new ArrayList<String>();
        if (program == null || program.nodes == null) {
            return result;
        }
        List<String> fullNames = new ArrayList<String>();
        for (int i = 0; i < program.nodes.size(); i++) {
            ProgramNode node = program.nodes.get(i);
            if (node == null || node.action == null) {
                continue;
            }
            ActionSpec spec = registry.get(node.action);
            if (spec == null || spec.impl == null || spec.impl.isEmpty()) {
                continue;
            }
            if (!fullNames.contains(spec.impl)) {
                fullNames.add(spec.impl);
            }
        }
        java.util.Collections.sort(fullNames);
        for (int i = 0; i < fullNames.size(); i++) {
            String full = fullNames.get(i);
            body.append("import ").append(full).append(";\n");
            int dot = full.lastIndexOf('.');
            result.add(dot < 0 ? full : full.substring(dot + 1));
        }
        return result;
    }

    private void appendFields(String teamColor) {
        body.append("    private static final TeamColor TEAM_COLOR = TeamColor.").append(teamColor)
                .append(";\n");
        body.append("    private static final Pose2d START_POSE = ")
                .append("TEAM_COLOR == TeamColor.BLUE ? HypParams.startPoseBlue : HypParams.startPoseRed;\n");
        body.append('\n');
        body.append("    private Telemetry telemetry;\n");
        body.append("    private ActionRunner actionRunner;\n");
        body.append("    private Chassis chassis;\n");
        body.append("    private MecanumDrive drive;\n");
        body.append("    private Sweeper sweeper;\n");
        body.append("    private Turret turret;\n");
        body.append("    private ElapsedTime matchTime;\n");
        body.append("    private AutoTelemetryPublisher publisher;\n");
        body.append('\n');
        body.append("    /** 当前 IR 节点下标；-1 = 未开始，nodes.length = 结束。 */\n");
        body.append("    private int currentNodeIndex = -1;\n");
        body.append("    /** 当前节点投递时刻（ms），用于 timeout 边。 */\n");
        body.append("    private long nodeStartMs = 0L;\n");
        body.append("    private boolean parkScheduled = false;\n");
        body.append('\n');
    }

    private void appendRunOpMode(String teamColor) {
        body.append("    @Override\n");
        body.append("    public void runOpMode() {\n");
        body.append("        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());\n");
        body.append("        actionRunner = new ActionRunner();\n");
        body.append("        RobotPosition.RobotPositioninit(hardwareMap, START_POSE, TEAM_COLOR);\n");
        body.append("        chassis = new Chassis(hardwareMap, TEAM_COLOR, actionRunner, telemetry, START_POSE);\n");
        body.append("        drive = RobotPosition.getInstance().getDrive();\n");
        body.append("        sweeper = new Sweeper(hardwareMap, telemetry);\n");
        body.append("        turret = new Turret(hardwareMap, telemetry);\n");
        body.append("        publisher = new AutoTelemetryPublisher(telemetry);\n");
        body.append('\n');
        body.append("        telemetry.addData(\"Status\", \"Initialized\");\n");
        body.append("        telemetry.update();\n");
        body.append("        waitForStart();\n");
        body.append('\n');
        body.append("        RobotStateStore.clear();\n");
        body.append("        EatPointTracker.clear();\n");
        body.append("        matchTime = new ElapsedTime();\n");
        body.append("        currentNodeIndex = 0;\n");
        body.append("        nodeStartMs = 0L;\n");
        body.append('\n');
        body.append("        while (opModeIsActive()) {\n");
        body.append("            RobotPosition.getInstance().update();\n");
        body.append("            long matchMs = (long) matchTime.milliseconds();\n");
        body.append("            long remainingMs = HypParams.AUTONOMOUS_DURATION_MS - matchMs;\n");
        body.append('\n');
        body.append("            // 兜底：剩余时间不足时强制停泊\n");
        body.append("            if (!parkScheduled && remainingMs <= HypParams.PARK_TIME_THRESHOLD_MS) {\n");
        body.append("                actionRunner.clear();\n");
        body.append("                actionRunner.add(new ParkInZoneAction(drive, TEAM_COLOR, matchTime,\n");
        body.append("                        HypParams.AUTONOMOUS_DURATION_MS, HypParams.PARK_TIME_THRESHOLD_MS));\n");
        body.append("                parkScheduled = true;\n");
        body.append("            }\n");
        body.append('\n');
        body.append("            if (!parkScheduled && !actionRunner.isBusy()) {\n");
        body.append("                currentNodeIndex = advance(currentNodeIndex, matchMs);\n");
        body.append("                if (currentNodeIndex >= 0 && currentNodeIndex < NODE_COUNT) {\n");
        body.append("                    startNode(currentNodeIndex);\n");
        body.append("                }\n");
        body.append("            }\n");
        body.append('\n');
        body.append("            actionRunner.update();\n");
        body.append('\n');
        body.append("            publisher.state(parkScheduled ? AutoTelemetryPublisher.STATE_PARKING\n");
        body.append("                            : AutoTelemetryPublisher.STATE_RUNNING)\n");
        body.append("                    .nodeId(nodeId(currentNodeIndex))\n");
        body.append("                    .elapsed(matchMs)\n");
        body.append("                    .remaining(remainingMs)\n");
        body.append("                    .queue(actionRunner.isBusy() ? \"busy\" : \"\")\n");
        body.append("                    .publish();\n");
        body.append("            turret.setTelemetry();\n");
        body.append("            telemetry.update();\n");
        body.append("        }\n");
        body.append('\n');
        body.append("        // 收尾\n");
        body.append("        RobotStateStore.savePose(RobotPosition.getInstance().getPose2d());\n");
        body.append("        sweeper.setStop();\n");
        body.append("        sweeper.update();\n");
        body.append("        turret.stop();\n");
        body.append("        chassis.stop();\n");
        body.append("        chassis.update(0, 0, 0);\n");
        body.append("    }\n");
    }

    /** 生成 {@code advance / startNode / nodeId / NODE_COUNT} 四个辅助成员。 */
    private void appendDispatchMethod() {
        List<ProgramNode> nodes = executableNodes();
        int count = nodes.size();

        body.append("    private static final int NODE_COUNT = ").append(count).append(";\n");
        body.append('\n');

        // nodeId()
        body.append("    /** 节点下标 → IR 节点 id（遥测用）。 */\n");
        body.append("    private static String nodeId(int index) {\n");
        body.append("        switch (index) {\n");
        for (int i = 0; i < count; i++) {
            body.append("            case ").append(i).append(": return \"")
                    .append(escapeJava(nodes.get(i).id)).append("\";\n");
        }
        body.append("            default: return \"\";\n");
        body.append("        }\n");
        body.append("    }\n");
        body.append('\n');

        // startNode()
        body.append("    /** 投递第 index 个节点的 action —— 每次都 new，ActionRunner 会跳过重复实例。 */\n");
        body.append("    private void startNode(int index) {\n");
        body.append("        nodeStartMs = (long) matchTime.milliseconds();\n");
        body.append("        switch (index) {\n");
        for (int i = 0; i < count; i++) {
            body.append("            case ").append(i).append(":\n");
            appendActionConstruction(nodes.get(i), "                ");
            body.append("                break;\n");
        }
        body.append("            default:\n");
        body.append("                break;\n");
        body.append("        }\n");
        body.append("    }\n");
        body.append('\n');

        // advance()
        body.append("    /** 三种边（onDone / timeout / gate）的判定，OR 语义。 */\n");
        body.append("    private int advance(int index, long matchMs) {\n");
        body.append("        if (index < 0) {\n");
        body.append("            return 0;\n");
        body.append("        }\n");
        body.append("        if (index >= NODE_COUNT) {\n");
        body.append("            return NODE_COUNT;\n");
        body.append("        }\n");
        body.append("        switch (index) {\n");
        for (int i = 0; i < count; i++) {
            ProgramNode node = nodes.get(i);
            body.append("            case ").append(i).append(": {\n");
            body.append("                long elapsedMs = matchMs - nodeStartMs;\n");
            // onDone：actionRunner 空闲即视为完成
            ProgramNode next = nextNode(node, nodes);
            body.append("                if (!actionRunner.isBusy()) {\n");
            body.append("                    return ").append(indexOf(next, nodes)).append(";\n");
            body.append("                }\n");
            // timeout
            List<Edge> timeouts = edgesOfKind(node, Edge.Kind.TIMEOUT);
            for (int j = 0; j < timeouts.size(); j++) {
                Edge edge = timeouts.get(j);
                body.append("                if (elapsedMs >= ").append(edge.ms).append("L) {\n");
                body.append("                    return ").append(indexOfId(edge.to, nodes)).append(";\n");
                body.append("                }\n");
            }
            // gate
            List<Edge> gates = edgesOfKind(node, Edge.Kind.GATE);
            for (int j = 0; j < gates.size(); j++) {
                Edge edge = gates.get(j);
                if (edge.guard == null || edge.guard.trim().isEmpty()) {
                    continue;
                }
                body.append("                if (").append(guardExpression(edge.guard)).append(") {\n");
                body.append("                    return ").append(indexOfId(edge.to, nodes)).append(";\n");
                body.append("                }\n");
            }
            body.append("                return index;\n");
            body.append("            }\n");
        }
        body.append("            default:\n");
        body.append("                return NODE_COUNT;\n");
        body.append("        }\n");
        body.append("    }\n");
    }

    /** 生成一个节点的 action 构造语句。 */
    private void appendActionConstruction(ProgramNode node, String indent) {
        ActionSpec spec = registry.get(node.action);
        if (spec == null) {
            body.append(indent).append("// 未注册的 action: ")
                    .append(escapeJava(node.action)).append('\n');
            return;
        }
        body.append(indent).append("// ").append(escapeJava(spec.name))
                .append(" (").append(escapeJava(node.action)).append(")\n");
        body.append(indent).append("actionRunner.add(")
                .append(instantiation(spec, node)).append(");\n");
    }

    /** 按 action id 生成 {@code new XxxAction(...)} 文本（参数从 node.params 取默认值）。 */
    private String instantiation(ActionSpec spec, ProgramNode node) {
        String id = spec.id;
        Map<String, String> params = node == null || node.params == null
                ? new java.util.LinkedHashMap<String, String>()
                : node.params;

        if ("shoot.autoAim".equals(id)) {
            return "new AutoAimAction(drive, turret)";
        }
        if ("intake.eat".equals(id)) {
            return "new EatAction(sweeper, " + longParam(params, "durationMs", 2500L) + "L)";
        }
        if ("motion.goToEatPoint".equals(id)) {
            return "new GoToEatPointAction(" + intParam(params, "pointIndex", 1) + ", sweeper)";
        }
        if ("motion.goToNearestEatPoint".equals(id)) {
            return "new GoToNearestEatPointAction(sweeper)";
        }
        if ("motion.goToShootArea".equals(id)) {
            return "new GoToShootAreaAction(TEAM_COLOR, " + intParam(params, "areaIndex", 1)
                    + ", RobotPosition.getInstance().getGoalPose(), "
                    + boolParam(params, "throughHive", false) + ")";
        }
        if ("motion.goToStopPose".equals(id)) {
            return "new GoToStopPose(drive, " + poseParam(params, "target") + ")";
        }
        if ("system.park".equals(id)) {
            return "new ParkInZoneAction(drive, TEAM_COLOR, matchTime,"
                    + " HypParams.AUTONOMOUS_DURATION_MS, " + longParam(params, "leadMs", 3000L) + "L)";
        }
        if ("shoot.autoCycle".equals(id)) {
            return "new AutoCycleAction(TEAM_COLOR, sweeper, turret,"
                    + " RobotPosition.getInstance().getGoalPose())";
        }
        if ("motion.goToNearestShootAreaAvoidHive".equals(id)) {
            return "new GoToNearestShootAreaAvoidHiveAction(TEAM_COLOR,"
                    + " RobotPosition.getInstance().getGoalPose(), sweeper)";
        }
        if ("motion.routineMove".equals(id)) {
            return "new RoutineMoveAction(TEAM_COLOR, " + poseParam(params, "target") + ", sweeper)";
        }
        // 兜底：不知道构造细节就留个 TODO
        return "/* TODO 手动补全 " + escapeJava(spec.impl == null ? id : spec.impl) + " */";
    }

    private static String longParam(Map<String, String> params, String key, long fallback) {
        String raw = params.get(key);
        if (raw == null || raw.trim().isEmpty() || raw.trim().startsWith("=")) {
            return Long.toString(fallback);
        }
        try {
            return Long.toString(Math.round(Double.parseDouble(raw.trim())));
        } catch (NumberFormatException e) {
            return Long.toString(fallback);
        }
    }

    private static String intParam(Map<String, String> params, String key, int fallback) {
        return longParam(params, key, (long) fallback);
    }

    private static String boolParam(Map<String, String> params, String key, boolean fallback) {
        String raw = params.get(key);
        if (raw == null || raw.trim().isEmpty() || raw.trim().startsWith("=")) {
            return Boolean.toString(fallback);
        }
        String trimmed = raw.trim();
        if ("true".equalsIgnoreCase(trimmed) || "1".equals(trimmed)) {
            return "true";
        }
        if ("false".equalsIgnoreCase(trimmed) || "0".equals(trimmed)) {
            return "false";
        }
        return Boolean.toString(fallback);
    }

    private static String poseParam(Map<String, String> params, String key) {
        String raw = params.get(key);
        if (raw == null || raw.trim().isEmpty()) {
            return "new Pose2d(0, 0, 0)";
        }
        String body = raw.trim();
        if (body.startsWith("=")) {
            body = body.substring(1).trim();
        }
        if (body.startsWith("[") && body.endsWith("]")) {
            body = body.substring(1, body.length() - 1);
        }
        String[] parts = body.split("[,;\\s]+");
        double[] values = new double[]{0.0d, 0.0d, 0.0d};
        for (int i = 0; i < parts.length && i < 3; i++) {
            try {
                values[i] = Double.parseDouble(parts[i].trim());
            } catch (NumberFormatException e) {
                values[i] = 0.0d;
            }
        }
        return "new Pose2d(" + trimNumber(values[0]) + ", " + trimNumber(values[1]) + ", "
                + "Math.toRadians(" + trimNumber(values[2]) + "))";
    }

    private static String trimNumber(double value) {
        if (value == Math.rint(value) && !Double.isInfinite(value)) {
            return Long.toString((long) value);
        }
        return Double.toString(value);
    }

    /** gate 表达式 → Java 表达式（把信号名映射成对应取值）。 */
    private String guardExpression(String guard) {
        StringBuilder builder = new StringBuilder();
        String text = guard == null ? "" : guard;
        int i = 0;
        while (i < text.length()) {
            char c = text.charAt(i);
            if (Character.isLetter(c) || c == '_') {
                int start = i;
                while (i < text.length()
                        && (Character.isLetterOrDigit(text.charAt(i)) || text.charAt(i) == '_'
                        || text.charAt(i) == '.')) {
                    i++;
                }
                String identifier = text.substring(start, i);
                builder.append(signalExpression(identifier));
            } else {
                builder.append(c);
                i++;
            }
        }
        return builder.toString();
    }

    /** 单个 gate 信号 → Java 取值表达式。 */
    private static String signalExpression(String identifier) {
        String name = identifier;
        if (name.startsWith("@prev.")) {
            name = name.substring("@prev.".length());
        }
        if (name.startsWith("@")) {
            name = name.substring(1);
        }
        String normalized = Expr.normalize(name);
        if ("ballcount".equals(normalized)) {
            return "RobotPosition.getInstance().getBallCount()";
        }
        if ("x".equals(normalized)) {
            return "RobotPosition.getInstance().getX()";
        }
        if ("y".equals(normalized)) {
            return "RobotPosition.getInstance().getY()";
        }
        if ("heading".equals(normalized) || "headingdeg".equals(normalized)
                || "theta".equals(normalized)) {
            return "Math.toDegrees(RobotPosition.getInstance().getTheta())";
        }
        if ("shots".equals(normalized) || "shotsfired".equals(normalized)) {
            return "shotsFired";
        }
        if ("cycles".equals(normalized) || "cyclesdone".equals(normalized)) {
            return "cyclesDone";
        }
        if ("remaining".equals(normalized) || "remainingms".equals(normalized)) {
            return "remainingMs";
        }
        // 未知信号：生成一个明确的 0，并留注释提醒
        return "0 /* 未知信号 " + identifier.replace("*/", "*_/") + " */";
    }

    private void appendHelpers() {
        body.append("    private int shotsFired = 0;\n");
        body.append("    private int cyclesDone = 0;\n");
        body.append("    private long remainingMs = HypParams.AUTONOMOUS_DURATION_MS;\n");
    }

    // ==================== IR 辅助 ====================

    /** 只取可执行（robot lane 且有 action）的节点，保持原顺序。 */
    private List<ProgramNode> executableNodes() {
        List<ProgramNode> result = new ArrayList<ProgramNode>();
        if (program == null || program.nodes == null) {
            return result;
        }
        for (int i = 0; i < program.nodes.size(); i++) {
            ProgramNode node = program.nodes.get(i);
            if (node != null && node.isRobotLane() && node.action != null && !node.action.isEmpty()) {
                result.add(node);
            }
        }
        return result;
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

    /** 下一个节点：显式 onDone 边优先，否则按列表顺序。 */
    private static ProgramNode nextNode(ProgramNode node, List<ProgramNode> nodes) {
        if (node == null) {
            return null;
        }
        List<Edge> onDone = edgesOfKind(node, Edge.Kind.ON_DONE);
        if (!onDone.isEmpty()) {
            ProgramNode target = findById(onDone.get(0).to, nodes);
            if (target != null) {
                return target;
            }
        }
        int index = nodes.indexOf(node);
        if (index >= 0 && index + 1 < nodes.size()) {
            return nodes.get(index + 1);
        }
        return null;
    }

    private static ProgramNode findById(String id, List<ProgramNode> nodes) {
        if (id == null) {
            return null;
        }
        for (int i = 0; i < nodes.size(); i++) {
            ProgramNode node = nodes.get(i);
            if (node != null && id.equals(node.id)) {
                return node;
            }
        }
        return null;
    }

    private static int indexOfId(String id, List<ProgramNode> nodes) {
        return indexOf(findById(id, nodes), nodes);
    }

    private static int indexOf(ProgramNode node, List<ProgramNode> nodes) {
        if (node == null) {
            return nodes.size();
        }
        int index = nodes.indexOf(node);
        return index < 0 ? nodes.size() : index;
    }

    /** Java 字符串字面量转义。 */
    private static String escapeJava(String text) {
        if (text == null) {
            return "";
        }
        StringBuilder builder = new StringBuilder(text.length() + 8);
        for (int i = 0; i < text.length(); i++) {
            char c = text.charAt(i);
            switch (c) {
                case '"':
                    builder.append("\\\"");
                    break;
                case '\\':
                    builder.append("\\\\");
                    break;
                case '\n':
                    builder.append("\\n");
                    break;
                case '\r':
                    builder.append("\\r");
                    break;
                case '\t':
                    builder.append("\\t");
                    break;
                default:
                    builder.append(c);
                    break;
            }
        }
        return builder.toString();
    }
}
