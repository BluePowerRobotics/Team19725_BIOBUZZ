package org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.webserver.websockets.FtcWebSocket;
import org.firstinspires.ftc.robotcore.internal.webserver.websockets.FtcWebSocketMessage;
import org.firstinspires.ftc.robotcore.internal.webserver.websockets.WebSocketNamespaceHandler;
import org.firstinspires.ftc.teamcode.Auto.AutoEditor.Json;

import java.util.Collections;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ConcurrentLinkedQueue;

/**
 * WebSocket namespace {@code "auto-editor"} 的服务端处理器（CONTRACT §3.1 / §3.2）。
 *
 * <p><b>线程模型（关键，README R2）</b>：{@code onMessage} 由 SDK 的 WebSocket 线程调用，
 * 可能是<b>任意线程</b>。本类因此<b>绝不</b>在回调里碰硬件、{@code ActionRunner}、文件或
 * {@code RobotPosition}——只做三件事：</p>
 * <ol>
 *   <li>把 {@link FtcWebSocketMessage} 解成 {@link Request}；</li>
 *   <li>塞进 {@link #incoming}（{@link ConcurrentLinkedQueue}）；</li>
 *   <li>返回 {@code true} 表示已接管。</li>
 * </ol>
 * <p>真正的执行发生在 {@code AutoProgramOpMode} 的主循环里：它每帧调用 {@link #poll()} 取请求，
 * 处理完通过 {@link Request#reply} / {@link Request#replyError} 回到 WS 线程（{@code FtcWebSocket.send}
 * 本身是线程安全的）。</p>
 *
 * <p><b>没有 OpMode 在跑时</b>：请求照样入队，但没人消费。为了不让前端干等，
 * 本类维护一个 {@link #executor}，未挂载时对 {@code program.run} / {@code calib.*} 之类
 * 需要硬件的请求直接回 {@code error}，而 {@code registry.get} / {@code program.list} 这类纯数据
 * 请求由 {@link #handleOffline(Request)} 就地应答。</p>
 */
public final class AutoEditorNamespaceHandler extends WebSocketNamespaceHandler {

    private static final String TAG = "AutoEditorWS";

    /** CONTRACT §3.1 的 namespace。 */
    public static final String NAMESPACE = "auto-editor";
    /** 协议版本（CONTRACT §3.2 welcome.proto）。 */
    public static final int PROTO = 1;
    /** 机器人标识（CONTRACT §3.2 welcome.robot）。 */
    public static final String ROBOT_NAME = "biobuzz";

    private static AutoEditorNamespaceHandler instance;

    /** 请求执行器：由 OpMode 在主循环里安装；{@code null} 表示当前没有 OpMode 在跑。 */
    public interface Executor {
        /** 在 OpMode 主循环线程上调用。实现方处理完必须 reply 或 replyError。 */
        void handle(Request request);

        /** 是否有程序正在运行（决定 welcome.hasProgram）。 */
        boolean hasProgram();
    }

    /** 一条入站请求。 */
    public static final class Request {
        /** 消息类型，如 {@code "program.save"}。 */
        public final String type;
        /** 解析后的 payload（缺省为 JSON null）。 */
        public final Json.Value payload;
        /** 请求 id（前端可选提供），响应原样回带。 */
        public final String rid;
        /** 收到时刻（ms，{@code System.currentTimeMillis()}）。 */
        public final long receivedMs;

        private final FtcWebSocket socket;

        Request(String type, Json.Value payload, String rid, long receivedMs, FtcWebSocket socket) {
            this.type = type == null ? "" : type;
            this.payload = payload == null ? Json.Value.NULL : payload;
            this.rid = rid;
            this.receivedMs = receivedMs;
            this.socket = socket;
        }

        /** 回一条成功响应（自动带 rid）。 */
        public void reply(String type, Json.Value payload) {
            AutoEditorNamespaceHandler.sendTo(socket, type, payload, rid);
        }

        /** 回一条 {@code error}。 */
        public void replyError(String message) {
            Json.Value value = Json.obj();
            value.put("message", message == null ? "unknown error" : message);
            AutoEditorNamespaceHandler.sendTo(socket, "error", value, rid);
        }

        @Override
        public String toString() {
            return "Request{" + type + ", rid=" + rid + "}";
        }
    }

    private final ConcurrentLinkedQueue<Request> incoming =
            new ConcurrentLinkedQueue<Request>();
    private final Set<FtcWebSocket> subscribers = Collections.newSetFromMap(
            new ConcurrentHashMap<FtcWebSocket, Boolean>());

    private volatile Executor executor;

    private AutoEditorNamespaceHandler() {
        super(NAMESPACE);
    }

    /** 进程级单例：注册一次，OpMode 反复挂载/卸载 executor。 */
    public static synchronized AutoEditorNamespaceHandler getInstance() {
        if (instance == null) {
            instance = new AutoEditorNamespaceHandler();
        }
        return instance;
    }

    /** 是否已经创建过（供 Attachment 判断是否需要注册）。 */
    public static synchronized boolean isCreated() {
        return instance != null;
    }

    // ==================== Executor 挂载 ====================

    public void setExecutor(Executor executor) {
        this.executor = executor;
        if (executor == null) {
            // OpMode 结束时清掉未处理请求，避免下次启动执行上一条命令
            incoming.clear();
        }
    }

    public Executor getExecutor() {
        return executor;
    }

    public boolean hasExecutor() {
        return executor != null;
    }

    // ==================== 入站队列 ====================

    /** OpMode 主循环每帧调用，取一条待处理请求；没有则返回 {@code null}。 */
    public Request poll() {
        return incoming.poll();
    }

    /** 队列里还有多少条未处理。 */
    public int pendingCount() {
        return incoming.size();
    }

    // ==================== SDK 回调（任意线程！） ====================

    @Override
    public void onSubscribe(FtcWebSocket webSocket) {
        if (webSocket == null) {
            return;
        }
        subscribers.add(webSocket);
        Executor current = executor;
        boolean hasProgram = current != null && current.hasProgram();
        Json.Value welcome = Json.obj();
        welcome.put("robot", ROBOT_NAME);
        welcome.put("version", PROTO);
        welcome.put("proto", (long) PROTO);
        welcome.put("hasProgram", hasProgram);
        sendTo(webSocket, "welcome", welcome, null);
    }

    @Override
    public void onUnsubscribe(FtcWebSocket webSocket) {
        if (webSocket != null) {
            subscribers.remove(webSocket);
        }
    }

    /**
     * 收到一条消息。<b>只入队，不做任何事</b>（可能跑在 WebSocket 线程上）。
     */
    @Override
    public boolean onMessage(FtcWebSocketMessage message, FtcWebSocket webSocket) {
        if (message == null) {
            return false;
        }
        String type = message.getType();
        if (type == null || type.isEmpty()) {
            return false;
        }

        Json.Value payload = Json.Value.NULL;
        String rid = null;
        if (message.hasPayload()) {
            String text = message.getPayload();
            try {
                Json.Value parsed = Json.parse(text);
                if (parsed.isObject() && parsed.has("payload")) {
                    // 兼容 {"rid":"1","payload":{...}} 的信封写法
                    rid = parsed.get("rid").isNull() ? null : parsed.get("rid").asString(null);
                    payload = parsed.get("payload");
                } else {
                    payload = parsed;
                    if (parsed.isObject() && parsed.has("rid")) {
                        rid = parsed.get("rid").asString(null);
                    }
                }
            } catch (RuntimeException e) {
                // payload 不是合法 JSON —— 当空对象处理，仍然把 type 交给主循环判错
                RobotLog.ee(TAG, e, "payload 不是合法 JSON: %s", text);
                payload = Json.obj();
            }
        }

        Request request = new Request(type, payload, rid, System.currentTimeMillis(), webSocket);

        if (executor == null) {
            // 没有 OpMode 在跑：纯数据请求就地应答，需要硬件的请求回 error
            handleOffline(request);
            return true;
        }
        incoming.add(request);
        return true;
    }

    /**
     * 离线（无 OpMode）时的兜底应答。只处理不碰硬件的请求。
     */
    private void handleOffline(Request request) {
        String type = request.type;
        if ("hello".equals(type)) {
            Json.Value welcome = Json.obj();
            welcome.put("robot", ROBOT_NAME);
            welcome.put("version", PROTO);
            welcome.put("proto", (long) PROTO);
            welcome.put("hasProgram", false);
            request.reply("welcome", welcome);
            return;
        }
        if ("program.list".equals(type)) {
            Json.Value names = Json.arr();
            try {
                java.util.List<String> list = ProgramStore.list();
                for (int i = 0; i < list.size(); i++) {
                    names.add(list.get(i));
                }
            } catch (RuntimeException e) {
                RobotLog.ee(TAG, e, "离线列出程序失败");
            }
            Json.Value value = Json.obj();
            value.put("names", names);
            request.reply("program.list", value);
            return;
        }
        if ("program.load".equals(type)) {
            String name = request.payload.get("name").asString(null);
            try {
                org.firstinspires.ftc.teamcode.Auto.AutoEditor.AutoProgram program =
                        ProgramStore.load(name);
                if (program == null) {
                    request.replyError("程序不存在: " + name);
                    return;
                }
                Json.Value value = Json.obj();
                value.put("name", name == null ? ProgramStore.MAIN_FILE : name);
                value.put("program", Json.parse(ProgramStore.toJson(program)));
                request.reply("program.loaded", value);
            } catch (RuntimeException e) {
                RobotLog.ee(TAG, e, "离线读取程序失败");
                request.replyError("读取程序失败: " + e.getMessage());
            }
            return;
        }
        if ("program.setMain".equals(type)) {
            String name = request.payload.get("name").asString(null);
            if (name == null || name.isEmpty()) {
                request.replyError("program.setMain 缺少 name 字段");
                return;
            }
            try {
                org.firstinspires.ftc.teamcode.Auto.AutoEditor.AutoProgram program =
                        ProgramStore.load(name);
                if (program == null) {
                    request.replyError("程序不存在: " + name);
                    return;
                }
                if (!ProgramStore.saveMain(program)) {
                    request.replyError("写主程序失败（存储不可写？）");
                    return;
                }
                Json.Value value = Json.obj();
                value.put("name", name);
                value.put("main", Boolean.TRUE);
                value.put("program", Json.parse(ProgramStore.toJson(program)));
                request.reply("program.saved", value);
            } catch (RuntimeException e) {
                RobotLog.ee(TAG, e, "离线设为主程序失败");
                request.replyError("设为主程序失败: " + e.getMessage());
            }
            return;
        }
        if ("registry.get".equals(type)) {
            try {
                request.reply("registry",
                        org.firstinspires.ftc.teamcode.Auto.AutoEditor.AutoActionRegistry
                                .getInstance().toJson());
            } catch (RuntimeException e) {
                RobotLog.ee(TAG, e, "离线输出 registry 失败");
                request.replyError("registry 生成失败: " + e.getMessage());
            }
            return;
        }
        request.replyError("没有正在运行的 AutoProgram，无法处理 " + type);
    }

    // ==================== 出站 ====================

    /** 向单个 socket 发送（线程安全）。 */
    private static void sendTo(FtcWebSocket socket, String type, Json.Value payload, String rid) {
        if (socket == null) {
            return;
        }
        String body = wrapPayload(payload, rid);
        try {
            socket.send(new FtcWebSocketMessage(NAMESPACE, type, body));
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, "发送 %s 失败", type);
        }
    }

    /**
     * 把 payload 包成信封 {@code {"rid":"..","payload":{...}}}。
     * 没有 rid 时直接发 payload 本体（省带宽）。
     */
    private static String wrapPayload(Json.Value payload, String rid) {
        String body = payload == null ? "{}" : payload.toString();
        if (rid == null || rid.isEmpty()) {
            return body;
        }
        StringBuilder builder = new StringBuilder(body.length() + rid.length() + 32);
        builder.append("{\"rid\":\"");
        builder.append(org.firstinspires.ftc.teamcode.utility.AutoTelemetryPublisher.escape(rid));
        builder.append("\",\"payload\":").append(body).append('}');
        return builder.toString();
    }

    /** 广播给本 namespace 的全部订阅者（由 OpMode 主循环调用）。 */
    public int broadcast(String type, Json.Value payload) {
        int sent = 0;
        for (FtcWebSocket socket : subscribers) {
            if (socket == null || !socket.isOpen()) {
                subscribers.remove(socket);
                continue;
            }
            sendTo(socket, type, payload, null);
            sent++;
        }
        return sent;
    }

    /** 广播一段已拼好的 JSON 文本（如遥测帧），避免重复构造 Json 树。 */
    public int broadcastRaw(String type, String payloadJson) {
        int sent = 0;
        for (FtcWebSocket socket : subscribers) {
            if (socket == null || !socket.isOpen()) {
                subscribers.remove(socket);
                continue;
            }
            try {
                socket.send(new FtcWebSocketMessage(NAMESPACE, type,
                        payloadJson == null ? "{}" : payloadJson));
                sent++;
            } catch (RuntimeException e) {
                RobotLog.ee(TAG, e, "广播 %s 失败", type);
            }
        }
        return sent;
    }

    public int subscriberCount() {
        return subscribers.size();
    }
}
