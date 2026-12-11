package org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Auto.AutoEditor.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.AutoEditor.Json;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Reader;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * AutoProgram 的磁盘存取（CONTRACT §3.2）。
 *
 * <p>存储位置：{@code AppUtil.getInstance().getSettingsFile("auto_program.json")} —— FTC App 私有
 * settings 目录，跨 OpMode、跨 App 重启、跨断电都保留。</p>
 *
 * <p>写入后调用 {@code FileDescriptor.sync()} 强制落盘，照抄 {@code utility/RobotStateStore.java}
 * 的做法：机器人常在写完文件后几秒内断电，只写页缓存会丢数据。</p>
 *
 * <p>多程序：主程序固定 {@code auto_program.json}；具名程序放同目录下的 {@code auto_programs/}
 * 子目录，一文件一份（文件名做安全化处理）。</p>
 *
 * <p>线程模型：只由 OpMode 主循环调用（WS 请求经队列 post 过来）。</p>
 */
public final class ProgramStore {

    private static final String TAG = "ProgramStore";

    /** 主程序文件名（CONTRACT §3.2）。 */
    public static final String MAIN_FILE = "auto_program.json";
    /** 具名程序子目录。 */
    public static final String PROGRAMS_DIR = "auto_programs";
    /** 单文件大小上限，防止把整个内存读爆。 */
    private static final long MAX_FILE_BYTES = 4L * 1024L * 1024L;

    private ProgramStore() {
    }

    // ==================== 主程序 ====================

    /** 读主程序；文件不存在/损坏返回 {@code null}。 */
    public static AutoProgram loadMain() {
        return load(MAIN_FILE);
    }

    /** 写主程序。 */
    public static boolean saveMain(AutoProgram program) {
        return save(MAIN_FILE, program);
    }

    public static boolean mainExists() {
        return fileFor(MAIN_FILE).exists();
    }

    /** 删除主程序。 */
    public static boolean deleteMain() {
        return delete(MAIN_FILE);
    }

    // ==================== 通用（按名字） ====================

    /**
     * 按名字读程序。{@code name} 为 {@code null}/空/{@code "auto_program"} 时读主程序。
     */
    public static AutoProgram load(String name) {
        File file = fileFor(name);
        if (!file.exists() || file.length() > MAX_FILE_BYTES) {
            return null;
        }
        String text = readText(file);
        if (text == null || text.trim().isEmpty()) {
            return null;
        }
        try {
            return fromJson(text);
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, "解析程序失败: %s", file.getAbsolutePath());
            return null;
        }
    }

    /** 按名字写程序。 */
    public static boolean save(String name, AutoProgram program) {
        if (program == null) {
            return false;
        }
        File file = fileFor(name);
        ensureParent(file);
        return writeText(file, toJson(program));
    }

    public static boolean delete(String name) {
        File file = fileFor(name);
        return !file.exists() || file.delete();
    }

    // ==================== 列表 ====================

    /**
     * 列出全部程序名（含主程序 {@code "auto_program"}，若存在）。
     * 返回的名字可直接传给 {@link #load(String)}。
     */
    public static List<String> list() {
        List<String> names = new ArrayList<String>();
        if (mainExists()) {
            names.add(stripJson(MAIN_FILE));
        }
        File dir = programsDir();
        File[] files = dir.isDirectory() ? dir.listFiles() : null;
        if (files != null) {
            for (int i = 0; i < files.length; i++) {
                File file = files[i];
                if (file == null || !file.isFile()) {
                    continue;
                }
                String fileName = file.getName();
                if (!fileName.toLowerCase(java.util.Locale.US).endsWith(".json")) {
                    continue;
                }
                names.add(stripJson(fileName));
            }
        }
        Collections.sort(names);
        return names;
    }

    private static String stripJson(String fileName) {
        String name = fileName;
        if (name.toLowerCase(java.util.Locale.US).endsWith(".json")) {
            name = name.substring(0, name.length() - 5);
        }
        return name;
    }

    // ==================== 序列化 ====================

    /** AutoProgram → JSON 文本（CONTRACT §1 结构）。 */
    public static String toJson(AutoProgram program) {
        if (program == null) {
            return "{}";
        }
        Json.Value root = Json.obj();
        root.put("version", (long) program.version);
        root.put("name", program.name == null ? "untitled" : program.name);
        root.put("teamColor", program.teamColor == null ? "RED" : program.teamColor);
        root.put("notes", program.notes == null ? "" : program.notes);

        Json.Value globals = Json.obj();
        if (program.globals != null) {
            for (java.util.Map.Entry<String, String> entry : program.globals.entrySet()) {
                if (entry.getKey() != null) {
                    globals.put(entry.getKey(), entry.getValue() == null ? "" : entry.getValue());
                }
            }
        }
        root.put("globals", globals);

        Json.Value nodes = Json.arr();
        if (program.nodes != null) {
            for (int i = 0; i < program.nodes.size(); i++) {
                nodes.add(nodeToJson(program.nodes.get(i)));
            }
        }
        root.put("nodes", nodes);

        Json.Value zones = Json.arr();
        if (program.allyZones != null) {
            for (int i = 0; i < program.allyZones.size(); i++) {
                zones.add(zoneToJson(program.allyZones.get(i)));
            }
        }
        root.put("allyZones", zones);

        return root.toString();
    }

    private static Json.Value nodeToJson(org.firstinspires.ftc.teamcode.Auto.AutoEditor.ProgramNode node) {
        Json.Value value = Json.obj();
        if (node == null) {
            return value;
        }
        value.put("id", node.id == null ? "" : node.id);
        value.put("lane", node.lane == null ? "robot" : node.lane.wireName);
        value.put("action", node.action == null ? "" : node.action);

        Json.Value time = Json.obj();
        time.put("start", node.startMs);
        time.put("dur", node.durMs);
        time.put("durKind", node.durKind == null ? "open" : node.durKind.wireName);
        value.put("t", time);

        Json.Value params = Json.obj();
        if (node.params != null) {
            for (java.util.Map.Entry<String, String> entry : node.params.entrySet()) {
                if (entry.getKey() != null) {
                    params.put(entry.getKey(), entry.getValue() == null ? "" : entry.getValue());
                }
            }
        }
        value.put("params", params);

        Json.Value out = Json.arr();
        if (node.out != null) {
            for (int i = 0; i < node.out.size(); i++) {
                out.add(edgeToJson(node.out.get(i)));
            }
        }
        value.put("out", out);
        return value;
    }

    private static Json.Value edgeToJson(org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge edge) {
        Json.Value value = Json.obj();
        if (edge == null) {
            return value;
        }
        value.put("to", edge.to == null ? "" : edge.to);
        value.put("kind", edge.kind == null ? "onDone" : edge.kind.wireName);
        if (edge.kind == org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge.Kind.TIMEOUT) {
            value.put("ms", edge.ms);
        }
        if (edge.kind == org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge.Kind.GATE) {
            value.put("guard", edge.guard == null ? "" : edge.guard);
        }
        return value;
    }

    private static Json.Value zoneToJson(
            org.firstinspires.ftc.teamcode.Auto.AutoEditor.AllyZoneRecipe zone) {
        Json.Value value = Json.obj();
        if (zone == null) {
            return value;
        }
        value.put("id", (long) zone.id);
        value.put("name", zone.name == null ? "" : zone.name);
        value.put("startMs", zone.startMs);
        value.put("endMs", zone.endMs);
        Json.Value poly = Json.arr();
        if (zone.poly != null) {
            for (int i = 0; i < zone.poly.size(); i++) {
                double[] point = zone.poly.get(i);
                if (point == null || point.length < 2) {
                    continue;
                }
                Json.Value pair = Json.arr();
                pair.add(point[0]);
                pair.add(point[1]);
                poly.add(pair);
            }
        }
        value.put("poly", poly);
        value.put("color", zone.color == null ? "#f59e0b" : zone.color);
        return value;
    }

    /** JSON 文本 → AutoProgram；解析失败抛 {@link Json.JsonException}。 */
    public static AutoProgram fromJson(String text) {
        Json.Value root = Json.parse(text);
        if (!root.isObject()) {
            throw new Json.JsonException("程序根节点必须是对象");
        }
        AutoProgram program = new AutoProgram();
        program.version = root.get("version").asInt(AutoProgram.CURRENT_VERSION);
        program.name = root.get("name").asString("untitled");
        program.teamColor = root.get("teamColor").asString("RED");
        program.notes = root.get("notes").asString("");

        Json.Value globals = root.get("globals");
        if (globals.isObject()) {
            for (String key : globals.keys()) {
                program.globals.put(key, globals.get(key).asString(""));
            }
        }

        Json.Value nodes = root.get("nodes");
        if (nodes.isArray()) {
            for (int i = 0; i < nodes.size(); i++) {
                org.firstinspires.ftc.teamcode.Auto.AutoEditor.ProgramNode node = nodeFromJson(nodes.get(i));
                if (node != null) {
                    program.nodes.add(node);
                }
            }
        }

        Json.Value zones = root.get("allyZones");
        if (zones.isArray()) {
            for (int i = 0; i < zones.size(); i++) {
                org.firstinspires.ftc.teamcode.Auto.AutoEditor.AllyZoneRecipe zone = zoneFromJson(zones.get(i));
                if (zone != null) {
                    program.allyZones.add(zone);
                }
            }
        }
        return program;
    }

    private static org.firstinspires.ftc.teamcode.Auto.AutoEditor.ProgramNode nodeFromJson(Json.Value value) {
        if (!value.isObject()) {
            return null;
        }
        org.firstinspires.ftc.teamcode.Auto.AutoEditor.ProgramNode node =
                new org.firstinspires.ftc.teamcode.Auto.AutoEditor.ProgramNode();
        node.id = value.get("id").asString("");
        node.lane = org.firstinspires.ftc.teamcode.Auto.AutoEditor.ProgramNode.Lane
                .fromWire(value.get("lane").asString("robot"));
        node.action = value.get("action").asString("");

        Json.Value time = value.get("t");
        if (time.isObject()) {
            node.startMs = time.get("start").asLong(0L);
            node.durMs = time.get("dur").asLong(0L);
            node.durKind = org.firstinspires.ftc.teamcode.Auto.AutoEditor.ProgramNode.DurKind
                    .fromWire(time.get("durKind").asString("open"));
        }

        Json.Value params = value.get("params");
        if (params.isObject()) {
            for (String key : params.keys()) {
                node.params.put(key, params.get(key).asString(""));
            }
        }

        Json.Value out = value.get("out");
        if (out.isArray()) {
            for (int i = 0; i < out.size(); i++) {
                org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge edge = edgeFromJson(out.get(i));
                if (edge != null) {
                    node.out.add(edge);
                }
            }
        }
        return node;
    }

    private static org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge edgeFromJson(Json.Value value) {
        if (!value.isObject()) {
            return null;
        }
        org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge edge =
                new org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge();
        edge.to = value.get("to").asString("");
        edge.kind = org.firstinspires.ftc.teamcode.Auto.AutoEditor.Edge.Kind
                .fromWire(value.get("kind").asString("onDone"));
        edge.ms = value.get("ms").asLong(0L);
        edge.guard = value.get("guard").isNull() ? null : value.get("guard").asString(null);
        return edge;
    }

    private static org.firstinspires.ftc.teamcode.Auto.AutoEditor.AllyZoneRecipe zoneFromJson(Json.Value value) {
        if (!value.isObject()) {
            return null;
        }
        org.firstinspires.ftc.teamcode.Auto.AutoEditor.AllyZoneRecipe zone =
                new org.firstinspires.ftc.teamcode.Auto.AutoEditor.AllyZoneRecipe();
        zone.id = value.get("id").asInt(0);
        zone.name = value.get("name").asString("");
        zone.startMs = value.get("startMs").asLong(0L);
        zone.endMs = value.get("endMs").asLong(0L);
        zone.color = value.get("color").asString("#f59e0b");
        Json.Value poly = value.get("poly");
        if (poly.isArray()) {
            for (int i = 0; i < poly.size(); i++) {
                Json.Value pair = poly.get(i);
                if (!pair.isArray() || pair.size() < 2) {
                    continue;
                }
                zone.poly.add(new double[]{pair.get(0).asDouble(0.0d), pair.get(1).asDouble(0.0d)});
            }
        }
        return zone;
    }

    // ==================== 文件系统 ====================

    /** 名字 → File。名字为空/主程序名 → 主文件；否则进 {@code auto_programs/} 子目录。 */
    private static File fileFor(String name) {
        String safe = safeName(name);
        if (safe.isEmpty() || stripJson(MAIN_FILE).equalsIgnoreCase(safe)) {
            return settingsFile(MAIN_FILE);
        }
        return new File(programsDir(), safe + ".json");
    }

    private static File settingsFile(String fileName) {
        try {
            return org.firstinspires.ftc.robotcore.internal.system.AppUtil.getInstance()
                    .getSettingsFile(fileName);
        } catch (RuntimeException e) {
            // 单测环境（无 Android Context）下 AppUtil 可能不可用 —— 退到 java.io.tmpdir
            RobotLog.ee(TAG, e, "AppUtil 不可用，退到临时目录");
            return new File(System.getProperty("java.io.tmpdir", "."), fileName);
        }
    }

    private static File programsDir() {
        File main = settingsFile(MAIN_FILE);
        File parent = main.getParentFile();
        if (parent == null) {
            parent = new File(System.getProperty("java.io.tmpdir", "."));
        }
        return new File(parent, PROGRAMS_DIR);
    }

    private static void ensureParent(File file) {
        File parent = file.getParentFile();
        if (parent != null && !parent.exists() && !parent.mkdirs() && !parent.exists()) {
            RobotLog.ee(TAG, "无法创建目录: %s", parent.getAbsolutePath());
        }
    }

    /** 文件名安全化：只保留字母数字与 {@code _ - .}，其余替换成 {@code _}。 */
    public static String safeName(String name) {
        if (name == null) {
            return "";
        }
        String trimmed = name.trim();
        if (trimmed.toLowerCase(java.util.Locale.US).endsWith(".json")) {
            trimmed = trimmed.substring(0, trimmed.length() - 5);
        }
        StringBuilder builder = new StringBuilder(trimmed.length());
        for (int i = 0; i < trimmed.length(); i++) {
            char c = trimmed.charAt(i);
            boolean ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
                    || (c >= '0' && c <= '9') || c == '_' || c == '-';
            builder.append(ok ? c : '_');
        }
        String safe = builder.toString();
        // 去掉前导点/下划线组合，避免生成隐藏文件或 ".."
        while (safe.startsWith(".")) {
            safe = safe.substring(1);
        }
        return safe;
    }

    // ==================== 读写 ====================

    private static String readText(File file) {
        try (Reader reader = new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8)) {
            StringBuilder builder = new StringBuilder((int) Math.min(file.length() + 16L, 1 << 20));
            char[] buffer = new char[4096];
            int read;
            while ((read = reader.read(buffer)) > 0) {
                builder.append(buffer, 0, read);
            }
            return builder.toString();
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "读取程序文件失败: %s", file.getAbsolutePath());
            return null;
        }
    }

    /**
     * 往 settings 目录写一份任意文本文件（AutoCalib 导出 {@code auto_calib.json} 用）。
     *
     * @param fileName settings 目录下的文件名
     * @return 是否写成功
     */
    public static boolean writeSettingsText(String fileName, String text) {
        if (fileName == null || fileName.isEmpty() || text == null) {
            return false;
        }
        return writeText(settingsFile(safeName(fileName) + ".json"), text);
    }

    /** 读 settings 目录下的任意文本文件；不存在/读失败返回 {@code null}。 */
    public static String readSettingsText(String fileName) {
        if (fileName == null || fileName.isEmpty()) {
            return null;
        }
        return readText(settingsFile(safeName(fileName) + ".json"));
    }

    private static boolean writeText(File file, String text) {
        try (FileOutputStream stream = new FileOutputStream(file);
             Writer writer = new OutputStreamWriter(stream, StandardCharsets.UTF_8)) {
            writer.write(text);
            writer.flush();
            // 强制落盘：机器人常在写入后几秒断电（照抄 RobotStateStore）
            stream.getFD().sync();
            return true;
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "写入程序文件失败: %s", file.getAbsolutePath());
            return false;
        }
    }
}
