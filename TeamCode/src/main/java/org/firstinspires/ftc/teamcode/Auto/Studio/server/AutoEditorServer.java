package org.firstinspires.ftc.teamcode.Auto.Studio.server;

import android.content.Context;
import android.content.res.AssetManager;
import android.util.Log;

import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;
import org.firstinspires.ftc.robotcore.internal.webserver.websockets.FtcWebSocket;
import org.firstinspires.ftc.robotcore.internal.webserver.websockets.FtcWebSocketMessage;
import org.firstinspires.ftc.robotcore.internal.webserver.websockets.WebSocketManager;
import org.firstinspires.ftc.robotcore.internal.webserver.websockets.WebSocketNamespaceHandler;
import org.firstinspires.ftc.robotserver.internal.webserver.MimeTypesUtil;
import org.firstinspires.ftc.teamcode.Auto.Studio.Json;
import org.firstinspires.ftc.teamcode.Auto.Studio.actions.BuiltinActions;
import org.firstinspires.ftc.teamcode.Auto.Studio.codegen.JavaPrinter;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ProgramParser;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionRegistry;

import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;

import fi.iki.elonen.NanoHTTPD;

/**
 * Serves the Auto Studio frontend at {@code /auto/} and exposes the v1
 * {@code auto-editor} WebSocket protocol on the Robot Controller web server.
 *
 * <p>Threading: {@link WebSocketNamespaceHandler} callbacks arrive on SDK
 * threads. Session-only requests (program files, registry, hello) are answered
 * inline. Time-sensitive requests ({@code program.run/stop}, {@code program.state},
 * {@code params.state}, {@code params.set}, {@code pick.record}) are queued and
 * executed by the host OpMode loop through {@link #pollHostRequest(long)}, so
 * OpMode and {@link org.firstinspires.ftc.teamcode.Auto.Studio.runtime.ProgramRunner}
 * state are only ever touched from the opmode thread.</p>
 */
public final class AutoEditorServer {
    private static final String TAG = "AutoEditorServer";
    public static final String NAMESPACE = "auto-editor";
    public static final int API_VERSION = 1;
    public static final String URL_PATH = "/auto";

    private static final AutoEditorServer INSTANCE = new AutoEditorServer();
    private static final String CACHE_CONTROL_IMMUTABLE = "public, max-age=31536000, immutable";
    private static final String CACHE_CONTROL_REVALIDATE = "no-cache";
    private static final String CACHE_CONTROL_NO_STORE = "no-store";

    /** A websocket subscriber counts as a live link only while it keeps sending (any) traffic. */
    public static final long WEB_LINK_TIMEOUT_MS = 2000L;

    private volatile WebSocketManager wsManager;
    private volatile boolean hostActive;
    private volatile boolean pickActive;
    private volatile Map<String, Object> lastStatus = defaultStatus();
    private volatile Map<String, Object> pickPose;
    private volatile boolean pickValid;
    private volatile boolean pickConfirmed;
    private volatile long lastWebActivityMs;
    private final java.util.concurrent.atomic.AtomicInteger subscribers =
            new java.util.concurrent.atomic.AtomicInteger();
    private final LinkedBlockingQueue<Request> hostQueue = new LinkedBlockingQueue<>();

    private AutoEditorServer() {
    }

    public static AutoEditorServer get() {
        return INSTANCE;
    }

    /** One request queued for the host OpMode thread. */
    public static final class Request {
        public final String type;
        public final Map<String, Object> payload;
        public final FtcWebSocket socket;
        public final String rid;

        Request(String type, Map<String, Object> payload, FtcWebSocket socket, String rid) {
            this.type = type;
            this.payload = payload;
            this.socket = socket;
            this.rid = rid;
        }
    }

    // ------------------------------------------------------------------
    // Registration hooks
    // ------------------------------------------------------------------

    /**
     * Registered by the SDK hook scanner. Signature must stay
     * {@code public static void f(Context, WebHandlerManager)}.
     */
    @WebHandlerRegistrar
    public static void register(Context context, WebHandlerManager manager) {
        if (context == null || manager == null) {
            return;
        }
        try {
            WebSocketManager wsm = manager.getWebServer().getWebSocketManager();
            if (wsm != null) {
                try {
                    wsm.registerNamespaceHandler(new WsHandler());
                } catch (IllegalArgumentException alreadyRegistered) {
                    // A previous hook pass already registered our singleton handler.
                }
                INSTANCE.wsManager = wsm;
            }
        } catch (Throwable t) {
            Log.e(TAG, "Auto Studio WebSocket registration failed", t);
        }
        try {
            registerAssets(context, manager);
        } catch (Throwable t) {
            Log.e(TAG, "Auto Studio asset registration failed", t);
        }
    }

    private static void registerAssets(Context context, WebHandlerManager manager) {
        AssetManager assets = context.getAssets();
        String indexAsset = "auto/index.html";
        if (!assetExists(assets, indexAsset)) {
            Log.w(TAG, "assets/auto/index.html not found; /auto/ will be unavailable");
        }
        registerAsset(assets, manager, "/auto", indexAsset, CACHE_CONTROL_NO_STORE);
        registerAsset(assets, manager, "/auto/", indexAsset, CACHE_CONTROL_NO_STORE);
        String visualizerIndex = "auto/visualizer/index.html";
        if (assetExists(assets, visualizerIndex)) {
            registerAsset(assets, manager, "/auto/visualizer", visualizerIndex, CACHE_CONTROL_NO_STORE);
            registerAsset(assets, manager, "/auto/visualizer/", visualizerIndex, CACHE_CONTROL_NO_STORE);
        }
        List<String> assetsList = new ArrayList<>();
        collectAssetPaths(assets, "auto", assetsList);
        for (String assetPath : assetsList) {
            if (assetPath.endsWith("/")) {
                continue;
            }
            String url = "/" + assetPath;
            registerAsset(assets, manager, url, assetPath, cacheControlFor(url));
        }
        // The RR Visualizer (embedded as a same-origin iframe at /auto/visualizer/)
        // references field images and a few helper assets by root-absolute URLs.
        // Mirror those files onto the root paths so the black-box app loads unchanged.
        List<String> fieldAssets = new ArrayList<>();
        collectAssetPaths(assets, "auto/fields", fieldAssets);
        for (String assetPath : fieldAssets) {
            if (assetPath.endsWith("/") || !assetPath.startsWith("auto/fields/")) {
                continue;
            }
            String rel = assetPath.substring("auto/fields/".length());
            registerAsset(assets, manager, "/fields/" + rel, assetPath, cacheControlFor(rel));
        }
        String[] rootHelpers = {
                "robot.png", "logo-duck.svg", "gif.worker.js", "loading.svg",
                "MecanumDuck.png", "JefferyThePotato.png", "favicon.ico",
                "manifest.webmanifest"
        };
        for (String helper : rootHelpers) {
            registerAsset(assets, manager, "/" + helper, "auto/" + helper, cacheControlFor(helper));
        }
        if (manager.getRegistered("/auto") == null) {
            Log.e(TAG, "/auto handler was not registered");
        }
    }

    private static void collectAssetPaths(AssetManager assets, String path, List<String> out) {
        String[] children;
        try {
            children = assets.list(path);
        } catch (IOException e) {
            out.add(path);
            return;
        }
        if (children == null || children.length == 0) {
            out.add(path);
            return;
        }
        for (String child : children) {
            collectAssetPaths(assets, path + "/" + child, out);
        }
    }

    private static boolean assetExists(AssetManager assets, String assetPath) {
        InputStream in = null;
        try {
            in = assets.open(assetPath);
            return true;
        } catch (IOException e) {
            return false;
        } finally {
            if (in != null) {
                try {
                    in.close();
                } catch (IOException ignored) {
                }
            }
        }
    }

    private static String cacheControlFor(String url) {
        String name = url.substring(url.lastIndexOf('/') + 1);
        // Vite emits hashed artifacts like index-AbC123_4.js; only these are immutable.
        if (name.matches(".*[.-][A-Za-z0-9_]{8,}\\.[A-Za-z0-9]+$")
                && !name.equals("index.html")) {
            return CACHE_CONTROL_IMMUTABLE;
        }
        return CACHE_CONTROL_REVALIDATE;
    }

    private static String mimeTypeFor(String assetPath) {
        String mime = MimeTypesUtil.determineMimeType(assetPath);
        if (mime != null) {
            return mime;
        }
        if (assetPath.endsWith(".webp")) {
            return "image/webp";
        }
        if (assetPath.endsWith(".svg")) {
            return "image/svg+xml";
        }
        if (assetPath.endsWith(".json")) {
            return "application/json";
        }
        return "application/octet-stream";
    }

    private static void registerAsset(AssetManager assets, WebHandlerManager manager,
                                      String url, String assetPath, String cacheControl) {
        if (manager.getRegistered(url) != null) {
            return;
        }
        if (!assetExists(assets, assetPath)) {
            return;
        }
        manager.register(url, new StaticAssetHandler(assets, assetPath, mimeTypeFor(assetPath), cacheControl));
    }

    private static final class StaticAssetHandler implements WebHandler {
        private final AssetManager assets;
        private final String assetPath;
        private final String mimeType;
        private final String cacheControl;

        StaticAssetHandler(AssetManager assets, String assetPath, String mimeType, String cacheControl) {
            this.assets = assets;
            this.assetPath = assetPath;
            this.mimeType = mimeType;
            this.cacheControl = cacheControl;
        }

        @Override
        public NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session) throws IOException {
            if (session.getMethod() != NanoHTTPD.Method.GET) {
                return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND, "text/plain", "not found");
            }
            InputStream in;
            try {
                in = assets.open(assetPath);
            } catch (IOException e) {
                return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND, "text/plain", "not found");
            }
            NanoHTTPD.Response response = NanoHTTPD.newChunkedResponse(NanoHTTPD.Response.Status.OK, mimeType, in);
            response.addHeader("Cache-Control", cacheControl);
            return response;
        }
    }

    // ------------------------------------------------------------------
    // Host lifecycle
    // ------------------------------------------------------------------

    /** Called by the host OpMode during init. */
    public void attachHost() {
        hostQueue.clear();
        hostActive = true;
        lastStatus = defaultStatus();
    }

    /** Called by the host OpMode during stop. */
    public void detachHost() {
        hostActive = false;
        hostQueue.clear();
        lastStatus = defaultStatus();
    }

    public boolean isHostActive() {
        return hostActive;
    }

    /** Called by the PickPose OpMode during init. */
    public void attachPick() {
        hostQueue.clear();
        pickActive = true;
        pickValid = false;
        pickConfirmed = false;
        markWebActivity();
    }

    /** Called by the PickPose OpMode during stop: clears the pick state for every client. */
    public void detachPick() {
        pickActive = false;
        pickValid = false;
        pickConfirmed = false;
        pickPose = null;
        broadcast("pick.state", pickPayload(null, false, false, false, false));
    }

    public boolean isPickActive() {
        return pickActive;
    }

    public int subscriberCount() {
        return subscribers.get();
    }

    public long lastWebActivityMs() {
        return lastWebActivityMs;
    }

    /** Refreshes the web link liveness timestamp. */
    public void markWebActivity() {
        lastWebActivityMs = System.currentTimeMillis();
    }

    /** True while at least one websocket subscriber has sent traffic within the timeout. */
    public boolean isWebLinkAlive(long nowMs) {
        return subscribers.get() > 0 && (nowMs - lastWebActivityMs) <= WEB_LINK_TIMEOUT_MS;
    }

    /** Blocking poll with timeout for the host OpMode loop. */
    public Request pollHostRequest(long timeoutMs) {
        if (timeoutMs <= 0) {
            return hostQueue.poll();
        }
        try {
            return hostQueue.poll(timeoutMs, TimeUnit.MILLISECONDS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return null;
        }
    }

    /** Store the latest runner status and broadcast it to all subscribers. */
    public void publishStatus(Map<String, Object> status) {
        lastStatus = status == null ? defaultStatus() : status;
        broadcast("program.state", lastStatus);
    }

    /** Update the pick pose (robot frame coords + heading in degrees) and broadcast it. */
    public void setPickPose(double x, double y, double headingDeg) {
        Map<String, Object> pose = new LinkedHashMap<>();
        pose.put("x", x);
        pose.put("y", y);
        pose.put("headingDeg", headingDeg);
        publishPickState(pose, true, pickConfirmed, pickActive, isWebLinkAlive(System.currentTimeMillis()));
    }

    /**
     * Structured pick.state broadcast. Web reads {@code payload.pose}; the flags clarify
     * whether the pose is valid, frozen (confirmed), driven by an active PickPose OpMode and
     * whether the live web link is still healthy.
     */
    public void publishPickState(Map<String, Object> pose, boolean valid, boolean confirmed,
                                 boolean active, boolean link) {
        pickPose = pose == null ? null : asPoseEnvelope(pose);
        pickValid = valid;
        pickConfirmed = confirmed;
        broadcast("pick.state", pickPayload(pose, valid, confirmed, active, link));
    }

    public Map<String, Object> currentPickPayload() {
        Map<String, Object> pose = pickPose == null ? null : Json.object(pickPose.get("pose"), "pose");
        return pickPayload(pose, pickValid, pickConfirmed, pickActive,
                isWebLinkAlive(System.currentTimeMillis()));
    }

    private static Map<String, Object> asPoseEnvelope(Map<String, Object> pose) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("pose", pose);
        return m;
    }

    private static Map<String, Object> pickPayload(Map<String, Object> pose, boolean valid,
                                                   boolean confirmed, boolean active, boolean link) {
        Map<String, Object> payload = new LinkedHashMap<>();
        payload.put("pose", pose);
        payload.put("valid", valid);
        payload.put("confirmed", confirmed);
        payload.put("active", active);
        payload.put("link", link);
        return payload;
    }

    public Map<String, Object> lastStatus() {
        return lastStatus;
    }

    // ------------------------------------------------------------------
    // Sending
    // ------------------------------------------------------------------

    public void reply(Request req, String type, Map<String, Object> payload) {
        sendTo(req == null ? null : req.socket, type, req == null ? null : req.rid, payload);
    }

    public void error(Request req, String code, String message) {
        sendTo(req == null ? null : req.socket, "error", req == null ? null : req.rid, errorPayload(code, message));
    }

    public void sendError(FtcWebSocket socket, String rid, String code, String message) {
        sendTo(socket, "error", rid, errorPayload(code, message));
    }

    public void broadcast(String type, Map<String, Object> payload) {
        WebSocketManager wsm = wsManager;
        if (wsm == null) {
            return;
        }
        try {
            Map<String, Object> body = envelope(null, type, payload);
            wsm.broadcastToNamespace(NAMESPACE, new FtcWebSocketMessage(NAMESPACE, type, Json.stringifyCompact(body)));
        } catch (Throwable ignored) {
            // Namespace may not be registered yet during startup/shutdown.
        }
    }

    public void sendTo(FtcWebSocket socket, String type, String rid, Map<String, Object> payload) {
        if (socket == null) {
            return;
        }
        try {
            if (socket.isOpen()) {
                Map<String, Object> body = envelope(rid, type, payload);
                socket.send(new FtcWebSocketMessage(NAMESPACE, type, Json.stringifyCompact(body)));
            }
        } catch (Throwable ignored) {
        }
    }

    private static Map<String, Object> envelope(String rid, String type, Map<String, Object> payload) {
        Map<String, Object> body = new LinkedHashMap<>();
        body.put("rid", rid);
        body.put("type", type);
        body.put("payload", withApiVersion(payload));
        return body;
    }

    private static Map<String, Object> withApiVersion(Map<String, Object> payload) {
        Map<String, Object> copy = new LinkedHashMap<>();
        copy.put("apiVersion", API_VERSION);
        if (payload != null) {
            copy.putAll(payload);
        }
        return copy;
    }

    private static Map<String, Object> errorPayload(String code, String message) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("code", code);
        m.put("message", message);
        return m;
    }

    private static Map<String, Object> defaultStatus() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("state", "IDLE");
        m.put("node", null);
        m.put("lastNode", null);
        m.put("lastOutcome", null);
        m.put("error", null);
        m.put("program", null);
        m.put("programName", null);
        return m;
    }

    // ------------------------------------------------------------------
    // Incoming messages
    // ------------------------------------------------------------------

    private static final class WsHandler extends WebSocketNamespaceHandler {
        WsHandler() {
            super(NAMESPACE);
        }

        @Override
        public void onSubscribe(FtcWebSocket webSocket) {
            INSTANCE.subscribers.incrementAndGet();
            INSTANCE.markWebActivity();
            INSTANCE.sendTo(webSocket, "welcome", null, INSTANCE.welcomePayload());
        }

        @Override
        public void onUnsubscribe(FtcWebSocket webSocket) {
            INSTANCE.subscribers.updateAndGet(n -> Math.max(0, n - 1));
        }

        @Override
        public boolean onMessage(FtcWebSocketMessage message, FtcWebSocket webSocket) {
            INSTANCE.handleIncoming(message, webSocket);
            return true;
        }
    }

    private Map<String, Object> welcomePayload() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("robot", "FTC Robot Controller");
        m.put("hostActive", hostActive);
        m.put("state", lastStatus);
        m.put("programs", ProgramStore.list());
        m.put("registry", BuiltinActions.registry().descriptorsJson());
        m.put("pick", pickPose == null ? null : pickPose.get("pose"));
        m.put("pickActive", pickActive);
        m.put("pickValid", pickValid);
        m.put("pickConfirmed", pickConfirmed);
        return m;
    }

    private void handleIncoming(FtcWebSocketMessage message, FtcWebSocket webSocket) {
        String type = message.getType();
        String rid = null;
        markWebActivity();
        try {
            Map<String, Object> envelope;
            try {
                envelope = Json.object(Json.parse(message.getPayload()), "message");
            } catch (RuntimeException e) {
                sendError(webSocket, null, "BAD_REQUEST", "invalid JSON payload: " + e.getMessage());
                return;
            }
            rid = asString(envelope.get("rid"));
            Object inner = envelope.get("payload");
            Map<String, Object> payload;
            if (inner == null) {
                payload = envelope;
            } else {
                try {
                    payload = Json.object(inner, "payload");
                } catch (RuntimeException e) {
                    sendError(webSocket, rid, "BAD_REQUEST", "payload must be an object");
                    return;
                }
            }
            if (handleImmediate(type, payload, webSocket, rid)) {
                return;
            }
            if (isHostType(type)) {
                boolean pickRequest = "pick.record".equals(type);
                if (!hostActive && !(pickRequest && pickActive)) {
                    sendError(webSocket, rid, "HOST_INACTIVE", "no AutoHost OpMode is running on the robot");
                    return;
                }
                hostQueue.add(new Request(type, payload, webSocket, rid));
                return;
            }
            sendError(webSocket, rid, "UNKNOWN_TYPE", "unknown message type: " + type);
        } catch (Throwable t) {
            sendError(webSocket, rid, "INTERNAL", describe(t));
        }
    }

    private static boolean isHostType(String type) {
        return "program.run".equals(type) || "program.stop".equals(type)
                || "program.state".equals(type) || "params.state".equals(type)
                || "params.set".equals(type) || "pick.record".equals(type);
    }

    /** @return true when fully handled here without involving the host OpMode. */
    private boolean handleImmediate(String type, Map<String, Object> payload,
                                    FtcWebSocket socket, String rid) {
        if ("hello".equals(type)) {
            sendTo(socket, "welcome", rid, welcomePayload());
            return true;
        }
        if ("registry.get".equals(type)) {
            Map<String, Object> m = new LinkedHashMap<>();
            m.put("actions", BuiltinActions.registry().descriptorsJson());
            sendTo(socket, "registry", rid, m);
            return true;
        }
        if ("program.list".equals(type)) {
            Map<String, Object> m = new LinkedHashMap<>();
            m.put("programs", ProgramStore.list());
            sendTo(socket, "program.list", rid, m);
            return true;
        }
        if ("program.load".equals(type)) {
            String name = asString(payload.get("name"));
            if (name == null) {
                sendError(socket, rid, "BAD_REQUEST", "name required");
                return true;
            }
            String raw;
            try {
                raw = ProgramStore.load(name);
            } catch (RuntimeException e) {
                sendError(socket, rid, "BAD_REQUEST", describe(e));
                return true;
            }
            if (raw == null) {
                sendError(socket, rid, "NOT_FOUND", "program not found: " + name);
                return true;
            }
            Map<String, Object> m = new LinkedHashMap<>();
            m.put("name", name);
            m.put("program", Json.parse(raw));
            sendTo(socket, "program.loaded", rid, m);
            return true;
        }
        if ("program.save".equals(type)) {
            Object programObj = payload.get("program");
            String name = asString(payload.get("name"));
            if (programObj == null) {
                sendError(socket, rid, "BAD_REQUEST", "program required");
                return true;
            }
            if (name == null && programObj instanceof Map) {
                name = asString(Json.object(programObj, "program").get("name"));
            }
            try {
                ProgramStore.validateName(name);
                ActionRegistry registry = BuiltinActions.registry();
                AutoProgram parsed = new ProgramParser(registry).parse(programObj);
                ProgramStore.save(name, Json.stringify(programObj));
                Map<String, Object> m = new LinkedHashMap<>();
                m.put("name", name);
                m.put("warnings", parsed.warnings);
                sendTo(socket, "program.saved", rid, m);
            } catch (RuntimeException e) {
                sendError(socket, rid, "PROGRAM_INVALID", describe(e));
            }
            return true;
        }
        if ("program.delete".equals(type)) {
            String name = asString(payload.get("name"));
            if (name == null) {
                sendError(socket, rid, "BAD_REQUEST", "name required");
                return true;
            }
            try {
                boolean removed = ProgramStore.delete(name);
                if (!removed) {
                    sendError(socket, rid, "NOT_FOUND", "program not found: " + name);
                    return true;
                }
                Map<String, Object> m = new LinkedHashMap<>();
                m.put("name", name);
                sendTo(socket, "program.deleted", rid, m);
            } catch (RuntimeException e) {
                sendError(socket, rid, "BAD_REQUEST", describe(e));
            }
            return true;
        }
        if ("pick.state".equals(type)) {
            sendTo(socket, "pick.state", rid, currentPickPayload());
            return true;
        }
        if ("pick.heartbeat".equals(type)) {
            Map<String, Object> m = new LinkedHashMap<>();
            m.put("t", System.currentTimeMillis());
            m.put("hostActive", hostActive);
            m.put("pickActive", pickActive);
            sendTo(socket, "pick.ack", rid, m);
            return true;
        }
        if ("program.export".equals(type)) {
            Object programObj = payload.get("program");
            if (programObj == null) {
                sendError(socket, rid, "BAD_REQUEST", "program required");
                return true;
            }
            try {
                ActionRegistry registry = BuiltinActions.registry();
                AutoProgram parsed = new ProgramParser(registry).parse(programObj);
                String packageName = asString(payload.get("packageName"));
                String className = asString(payload.get("className"));
                if (className == null || className.trim().isEmpty()) {
                    className = JavaPrinter.suggestClassName(parsed);
                }
                String source = JavaPrinter.generate(parsed, packageName, className);
                Map<String, Object> m = new LinkedHashMap<>();
                m.put("packageName", JavaPrinter.normalizePackage(packageName));
                m.put("className", JavaPrinter.sanitizeClassName(className));
                m.put("fileName", JavaPrinter.fileName(className));
                m.put("source", source);
                sendTo(socket, "program.java", rid, m);
            } catch (RuntimeException e) {
                sendError(socket, rid, "PROGRAM_INVALID", describe(e));
            }
            return true;
        }
        return false;
    }

    private static String asString(Object v) {
        return v instanceof String ? (String) v : null;
    }

    private static String describe(Throwable t) {
        String msg = t.getMessage();
        return msg == null || msg.isEmpty() ? t.getClass().getSimpleName() : msg;
    }
}
