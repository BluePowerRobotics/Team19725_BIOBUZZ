package org.firstinspires.ftc.teamcode.Auto.AutoEditor.Server;

import android.app.Activity;
import android.content.Context;
import android.content.res.AssetManager;

import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;
import org.firstinspires.ftc.robotcore.internal.webserver.websockets.WebSocketManager;

import java.io.IOException;
import java.io.InputStream;

import fi.iki.elonen.NanoHTTPD;

/**
 * 把 AutoEditor 的前端与 WebSocket 通道挂到 RobotController 自带的 Web 服务上。
 *
 * <p><b>端口分配</b>（README §3.1 / §3.2，方案 A）：</p>
 * <ul>
 *   <li><b>8080</b> = RobotController 的 Program &amp; Manage HTTP 服务
 *       （{@code CoreRobotWebServer.DEFAULT_PORT}）。静态资产挂 {@code /auto} 与 {@code /auto/}。</li>
 *   <li><b>8081</b> = SDK 原生 WebSocket（{@code // The websocket port is the HTTP port + 1}）。
 *       namespace {@code "auto-editor"}。</li>
 * </ul>
 *
 * <p><b>降级</b>：{@code registerNamespaceHandler} 在 namespace 非法/保留/已注册时抛
 * {@link IllegalArgumentException}，在 WebSocket 服务没起来时可能抛别的 RuntimeException。
 * 任何一种都只记日志，<b>绝不</b>让异常冒到 FTC App 的注册流程里——否则整个 OpMode 列表都加载不出来。</p>
 *
 * <p>静态资产注册照抄 {@code FtcDashboard.addAssetWebHandlers} 的写法：递归遍历 assets 目录，
 * 目录里的文件逐个注册成 {@link WebHandler}。资产根目录是 {@code "auto"}。</p>
 */
public final class AutoEditorAttachment {

    private static final String TAG = "AutoEditorAttach";

    /** 静态资产根目录（{@code TeamCode/src/main/assets/auto}）。 */
    public static final String ASSET_ROOT = "auto";
    /** 入口页（相对 assets）。 */
    public static final String INDEX_ASSET = ASSET_ROOT + "/index.html";
    /** HTTP 挂载点。 */
    public static final String HTTP_MOUNT = "/auto";

    private static volatile boolean namespaceRegistered;
    private static volatile boolean assetsRegistered;

    private AutoEditorAttachment() {
    }

    /**
     * FTC App 启动时由 {@code @WebHandlerRegistrar} 机制调用（每个注册器一次）。
     *
     * <p>注意：FTC App 会在加载 OpMode 列表前扫描全部 {@code @WebHandlerRegistrar} 静态方法，
     * 因此这里的任何异常都会影响 App 启动，必须全部 catch。</p>
     */
    @WebHandlerRegistrar
    public static void attach(Context context, WebHandlerManager manager) {
        if (manager == null) {
            RobotLog.ee(TAG, "WebHandlerManager 为 null，跳过 AutoEditor 挂载");
            return;
        }
        registerNamespaceHandler(manager);
        registerStaticAssets(manager);
    }

    // ==================== WebSocket namespace ====================

    /**
     * 注册 namespace {@code "auto-editor"}（8081）。
     * 失败时只记日志 —— 前端会拿不到数据，但机器人照常能跑 OpMode。
     */
    public static boolean registerNamespaceHandler(WebHandlerManager manager) {
        if (namespaceRegistered) {
            return true;
        }
        try {
            com.qualcomm.robotcore.util.WebServer webServer = manager.getWebServer();
            if (webServer == null) {
                RobotLog.ee(TAG, "WebServer 为 null，跳过 WebSocket namespace 注册");
                return false;
            }
            WebSocketManager webSocketManager = webServer.getWebSocketManager();
            if (webSocketManager == null) {
                RobotLog.ee(TAG, "WebSocketManager 为 null（8081 可能未启用），降级：仅静态资产可用");
                return false;
            }
            webSocketManager.registerNamespaceHandler(AutoEditorNamespaceHandler.getInstance());
            namespaceRegistered = true;
            RobotLog.ii(TAG, "已注册 WebSocket namespace: %s",
                    AutoEditorNamespaceHandler.NAMESPACE);
            return true;
        } catch (IllegalArgumentException e) {
            // namespace 非法 / 保留 / 已被注册
            RobotLog.ee(TAG, e, "注册 namespace %s 被拒绝（可能已注册），降级继续",
                    AutoEditorNamespaceHandler.NAMESPACE);
            return false;
        } catch (RuntimeException e) {
            // WebSocket 服务未启动等
            RobotLog.ee(TAG, e, "注册 namespace %s 失败，降级继续（仅静态资产可用）",
                    AutoEditorNamespaceHandler.NAMESPACE);
            return false;
        }
    }

    public static boolean isNamespaceRegistered() {
        return namespaceRegistered;
    }

    // ==================== 静态资产（8080 /auto） ====================

    /**
     * 把 {@code assets/auto/} 挂到 {@code http://<robot>:8080/auto/}。
     * 目录不存在时安静跳过（前端还没构建出来是常态）。
     */
    public static boolean registerStaticAssets(WebHandlerManager manager) {
        if (assetsRegistered) {
            return true;
        }
        AssetManager assetManager = assetManager();
        if (assetManager == null) {
            RobotLog.ee(TAG, "拿不到 AssetManager，跳过静态资产注册");
            return false;
        }
        try {
            // 与 FtcDashboard 一致：先挂入口，再递归挂目录内容
            manager.register(HTTP_MOUNT, newStaticAssetHandler(assetManager, INDEX_ASSET));
            manager.register(HTTP_MOUNT + "/", newStaticAssetHandler(assetManager, INDEX_ASSET));
            addAssetWebHandlers(manager, assetManager, ASSET_ROOT);
            assetsRegistered = true;
            RobotLog.ii(TAG, "已注册静态资产 %s → %s", ASSET_ROOT, HTTP_MOUNT);
            return true;
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, "注册静态资产失败，降级继续");
            return false;
        }
    }

    public static boolean isAssetsRegistered() {
        return assetsRegistered;
    }

    /**
     * 照抄 {@code FtcDashboard.addAssetWebHandlers}：递归遍历 assets 目录并逐个注册。
     *
     * <p>关键点：{@code AssetManager.list()} 对<b>目录</b>返回子项、对<b>文件</b>返回空数组，
     * 所以不能只靠"有没有子项"判断——文件名带点（{@code a/b/c.js}）才是文件，直接注册；
     * 否则当目录继续递归。早期版本漏了注册那一支，导致所有文件都被跳过。</p>
     */
    private static void addAssetWebHandlers(WebHandlerManager manager, AssetManager assetManager,
                                            String path) {
        try {
            String[] list = assetManager.list(path);
            if (list == null || list.length == 0) {
                return;
            }
            for (int i = 0; i < list.length; i++) {
                String file = list[i];
                if (file == null || file.isEmpty()) {
                    continue;
                }
                final String filePath = path + "/" + file;
                if (file.indexOf('.') >= 0) {
                    // 是文件：注册为 <HTTP_MOUNT>/<相对路径>
                    manager.register("/" + filePath, newStaticAssetHandler(assetManager, filePath));
                } else {
                    addAssetWebHandlers(manager, assetManager, filePath);
                }
            }
        } catch (IOException e) {
            // assets 里没有这个目录时会抛 —— 说明前端产物缺失，属于预期降级
            RobotLog.ww(TAG, "assets 目录 %s 不可读（前端可能未构建）: %s", path, e.getMessage());
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, "遍历 assets 目录 %s 失败", path);
        }
    }

    /** 单个静态文件 → WebHandler（照抄 FtcDashboard.newStaticAssetHandler）。 */
    private static WebHandler newStaticAssetHandler(final AssetManager assetManager,
                                                    final String file) {
        return new WebHandler() {
            @Override
            public NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session)
                    throws IOException {
                if (session.getMethod() != NanoHTTPD.Method.GET) {
                    return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND,
                            NanoHTTPD.MIME_PLAINTEXT, "");
                }
                InputStream stream;
                try {
                    stream = assetManager.open(file);
                } catch (IOException e) {
                    return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND,
                            NanoHTTPD.MIME_PLAINTEXT, "asset not found: " + file);
                }
                return NanoHTTPD.newChunkedResponse(NanoHTTPD.Response.Status.OK,
                        mimeTypeOf(file), stream);
            }
        };
    }

    /**
     * 极简 MIME 判断。不用 {@code MimeTypesUtil}：它虽然在 RobotServer 里，
     * 但属于 {@code org.firstinspires.ftc.robotserver.internal} 内部包，
     * 跨版本可能改名；这里只服务几个固定扩展名，自己判断更稳。
     */
    private static String mimeTypeOf(String file) {
        String lower = file == null ? "" : file.toLowerCase(java.util.Locale.US);
        if (lower.endsWith(".html") || lower.endsWith(".htm")) {
            return "text/html";
        }
        if (lower.endsWith(".js")) {
            return "application/javascript";
        }
        if (lower.endsWith(".css")) {
            return "text/css";
        }
        if (lower.endsWith(".json")) {
            return "application/json";
        }
        if (lower.endsWith(".svg")) {
            return "image/svg+xml";
        }
        if (lower.endsWith(".png")) {
            return "image/png";
        }
        if (lower.endsWith(".jpg") || lower.endsWith(".jpeg")) {
            return "image/jpeg";
        }
        if (lower.endsWith(".webp")) {
            return "image/webp";
        }
        if (lower.endsWith(".ico")) {
            return "image/x-icon";
        }
        if (lower.endsWith(".woff2")) {
            return "font/woff2";
        }
        if (lower.endsWith(".woff")) {
            return "font/woff";
        }
        if (lower.endsWith(".map")) {
            return "application/json";
        }
        return "application/octet-stream";
    }

    /** 取 AssetManager：优先 {@code AppUtil.getActivity()}，拿不到则降级返回 {@code null}。 */
    private static AssetManager assetManager() {
        try {
            Activity activity = AppUtil.getInstance().getActivity();
            if (activity == null) {
                return null;
            }
            return activity.getAssets();
        } catch (RuntimeException e) {
            RobotLog.ee(TAG, e, "获取 Activity/AssetManager 失败");
            return null;
        }
    }
}
