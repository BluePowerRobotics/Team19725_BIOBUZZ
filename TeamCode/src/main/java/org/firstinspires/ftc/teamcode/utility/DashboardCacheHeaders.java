package org.firstinspires.ftc.teamcode.utility;

import android.content.Context;
import android.content.res.AssetManager;

import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicBoolean;

import fi.iki.elonen.NanoHTTPD;

/**
 * 给内嵌 dashboard 的静态资源补上 HTTP 缓存头。
 *
 * <h2>它解决的现象</h2>
 * 改完 dashboard 代码、重新打包 APK、驱动站上也确实跑的是新版，可电脑浏览器打开
 * {@code /dash} 仍显示旧界面，必须「清空缓存并硬性重新加载」才会更新。
 *
 * <h2>根因</h2>
 * FtcDashboard 0.5.1 注册静态资源时用的处理器是
 * <pre>
 *   if (session.getMethod() == NanoHTTPD.Method.GET) {
 *       String mimeType = MimeTypesUtil.determineMimeType(file);
 *       return NanoHTTPD.newChunkedResponse(NanoHTTPD.Response.Status.OK, mimeType,
 *                                          assetManager.open(file));
 *   }
 *   return NanoHTTPD.newFixedLengthResponse(Response.Status.NOT_FOUND, MIME_PLAINTEXT, "");
 * </pre>
 * 它<strong>一个缓存相关的响应头都不发</strong>（NanoHTTPD 的 {@code Response.send()}
 * 自己也只在 {@code Date} 缺失时补一个 Date，从不发 Cache-Control / ETag /
 * Last-Modified）。没有缓存头时浏览器只能按启发式规则自己猜新鲜度，于是
 * {@code index.html} 与它引用的旧 hash js 被长期复用 —— 机器人上早就是新文件，
 * 浏览器却还在用缓存里的旧文件。
 *
 * <h2>做法</h2>
 * 用 FTC SDK 官方的 {@link WebHandlerRegistrar} 钩子把同一批 URL 重新
 * {@code register} 一遍。{@code RobotWebHandlerManager} 内部是
 * {@link ConcurrentHashMap}，后注册覆盖先注册、命中即返回、未命中才回落到内置的
 * {@code ServeAsset}，所以重新注册能干净接管这批路径。
 *
 * <p>处理器本体<strong>不重新实现取流与 MIME 判定</strong>，而是把 SDK 原来那个
 * 处理器缓存下来、照常调用，只在它返回的 {@link NanoHTTPD.Response} 上补
 * {@code addHeader}。这样行为与原版逐字节一致，不依赖任何 SDK 内部工具类。
 *
 * <h2>缓存策略（按 Vite 的产物形态分三类）</h2>
 * <ul>
 *   <li>{@code index.html} → {@code no-store}。页面是唯一入口，缓存住它等于连它指向的
 *       旧 hash 资产一起复活。</li>
 *   <li>{@code <name>.<8 位十六进制>.<ext>} → {@code immutable} 长缓存。文件名带内容
 *       哈希，内容一变名字就变，换版后是全新 URL，不可能拿到旧内容。</li>
 *   <li>其余（如 {@code decode.webp}）→ {@code no-cache}，每次回源校验。</li>
 * </ul>
 *
 * <h2>为什么交给一个短命的后台线程反复核对</h2>
 * {@code AnnotatedHooksClassFilter} 把带注解的钩子方法收在 {@code HashSet<Method>} 里，
 * 遍历顺序<strong>不可预测</strong>：本次注册可能排在 FtcDashboard 自己的
 * {@code attachWebServer} 之前，那样就没有原处理器可包装，随后还会被它覆盖回去。
 * 而钩子的调用时机（Activity {@code onServiceBind} 内、OpMode 之前）之后没有任何
 * 「更晚」的注入口可用。
 *
 * <p>所以注册分两步：能立刻包装就包装；不能就等一小会儿再核对 —— 也就是等
 * FtcDashboard 把原处理器装上之后再包装。<strong>只有确认原处理器存在时才覆盖</strong>，
 * 从不往空位注册自己的处理器，因此任何注册顺序都能收敛到正确状态。
 *
 * <p>这个核对线程是<strong>有界且自动退出</strong>的：那一次同步遍历极快，观察窗口
 * （{@link #WATCH_PERIOD_MS} × {@link #WATCH_TICKS}，最长 4s）内必然收敛，收敛即结束，
 * 不留常驻线程。Service 重绑会再次触发本钩子、重新观察一轮，因此重绑后的状态同样会被纠正。
 */
public final class DashboardCacheHeaders {

    private static final String TAG = "DashboardCacheHeaders";

    /** index.html 用：彻底不缓存。 */
    private static final String CACHE_CONTROL_NO_STORE =
            "no-store, no-cache, must-revalidate, max-age=0";
    /** 带内容哈希的资产用：一年 + immutable。 */
    private static final String CACHE_CONTROL_IMMUTABLE = "public, max-age=31536000, immutable";
    /** 不带哈希的资产用：每次回源校验。 */
    private static final String CACHE_CONTROL_REVALIDATE = "no-cache";

    /** 观察窗口：每轮间隔（毫秒）。遍历在绑定内同步完成，几十毫秒足够。 */
    private static final long WATCH_PERIOD_MS = 25L;
    /** 观察窗口：最多轮数（25ms × 160 = 4s，远超正常绑定耗时）。 */
    private static final int WATCH_TICKS = 160;

    /**
     * URL → 包装处理器。用 {@link ConcurrentHashMap} 让后台线程与注册线程安全共享，
     * 同时保证同一个 URL 只建一个包装对象（{@code getRegistered} 的相等性判断依赖它）。
     */
    private static final ConcurrentHashMap<String, CachingAssetHandler> HANDLERS =
            new ConcurrentHashMap<>();

    private static final AtomicBoolean WATCHER_RUNNING = new AtomicBoolean(false);

    private DashboardCacheHeaders() {
    }

    /**
     * 覆盖注册 dashboard 静态资源的处理器，为响应补上缓存头。
     *
     * <p>签名必须是 {@code public static void f(Context, WebHandlerManager)} ——
     * {@code AnnotatedHooksClassFilter.exploreClass} 只收 {@code PUBLIC|STATIC}
     * 且参数恰好 2 个的方法。
     */
    @WebHandlerRegistrar
    public static void registerDashboardCacheHeaders(Context context, WebHandlerManager manager) {
        if (context == null || manager == null) {
            return;
        }
        try {
            List<String> paths = collectAssetPaths(context.getAssets());
            // 先立即尝试一遍：若本次恰好排在 FtcDashboard 之后，这一步就把处理器包好了。
            wrapAll(paths, manager);
            // 无论上面是否全部成功，都再观察一小会儿。原因见 watchUntilWrapped 的注释：
            // 本次钩子遍历还没走完，紧跟其后的 FtcDashboard.attachWebServer 仍可能把
            // 我们的处理器覆盖回去（包括重绑时「上一轮已包好、这一轮被换掉」的情况）。
            watchUntilWrapped(manager, paths);
        } catch (RuntimeException e) {
            // 缓存头只是体验问题，绝不能因为它让整个机器人初始化失败。
            RobotLog.ee(TAG, e, "设置 dashboard 缓存头失败，回落到 SDK 默认（无缓存头）行为");
        }
    }

    /**
     * 针对一个 URL：确保「原处理器被包装」，并把它注册上去。
     *
     * @return 该 URL 现在是否已是包装处理器
     *
     * <p>关键约束：<strong>只有原处理器确实存在时才覆盖</strong>。若此刻
     * {@code getRegistered} 返回 null（FtcDashboard 还没注册到这一步），就什么也不做，
     * 留给观察线程下一轮再试 —— 否则会把自己的处理器写进空位，包装对象从此没有可委托
     * 的目标，永远失去缓存头。
     */
    private static boolean ensureWrapper(String path, WebHandlerManager manager) {
        WebHandler current = manager.getRegistered(path);
        if (current == null) {
            // 原处理器尚未注册：什么都不做，下一轮再看。
            return false;
        }
        if (current instanceof CachingAssetHandler) {
            // 已经是我们这份，且已包好原处理器，无需重复注册。
            return true;
        }
        // current 就是 SDK 的原处理器（或注册方后来换掉的同类处理器），包装它。
        CachingAssetHandler wrapper = HANDLERS.get(path);
        if (wrapper == null) {
            CachingAssetHandler fresh =
                    new CachingAssetHandler(path, cacheControlFor(path), current);
            wrapper = HANDLERS.putIfAbsent(path, fresh);
            if (wrapper == null) {
                wrapper = fresh;
            } else {
                // 并发建过一次：把当前这个原处理器交给已有的包装对象。
                wrapper.setDelegate(current);
            }
        } else {
            // Service 重绑后 FtcDashboard 换上了新的原处理器，包装对象改为委托它。
            wrapper.setDelegate(current);
        }
        manager.register(path, wrapper);
        return true;
    }

    /**
     * 起一个短命的后台线程反复核对，直到所有 URL 都换成了包装处理器、或超时为止。
     *
     * <p>为什么只需要「短命」：钩子只在 Service 绑定时被调用（每次绑定都会再调一次），
     * 而注册顺序的不确定性也只存在于那一次同步遍历之内。遍历是同步且极快的，所以
     * 稍等片刻之后看到的状态就是最终状态；观察窗口内收敛即可，收敛后线程立即退出，
     * 不会留一个 1Hz 的常驻线程。下一次重绑会重新触发本方法、重新观察。
     */
    private static void watchUntilWrapped(final WebHandlerManager manager,
                                          final List<String> paths) {
        if (!WATCHER_RUNNING.compareAndSet(false, true)) {
            return;
        }
        Thread thread = new Thread(new Runnable() {
            @Override
            public void run() {
                try {
                    // 先让出 CPU，等 callWebHandlerRegistrarMethods 的同步遍历跑完，
                    // 这样看到的就是最终状态；也顺带避开与注册线程的先后竞争。
                    for (int tick = 0; tick < WATCH_TICKS; tick++) {
                        try {
                            Thread.sleep(WATCH_PERIOD_MS);
                        } catch (InterruptedException e) {
                            Thread.currentThread().interrupt();
                            return;
                        }
                        if (wrapAll(paths, manager)) {
                            return;
                        }
                    }
                    RobotLog.ww(TAG, "等待 dashboard 原处理器超时，%d 个 URL 未包装", paths.size());
                } finally {
                    WATCHER_RUNNING.set(false);
                }
            }
        }, "dash-cache-headers");
        thread.setDaemon(true);
        // 低于 OpMode 主循环，避免与 100ms 级控制周期抢 CPU。
        thread.setPriority(Thread.MIN_PRIORITY);
        thread.start();
    }

    /** 对每个 URL 做一次 ensureWrapper；全部已包装返回 true。 */
    private static boolean wrapAll(List<String> paths, WebHandlerManager manager) {
        boolean all = true;
        for (String path : paths) {
            try {
                if (!ensureWrapper(path, manager)) {
                    all = false;
                }
            } catch (RuntimeException e) {
                all = false;
                RobotLog.ee(TAG, e, "核对 dashboard 缓存头失败: %s", path);
            }
        }
        return all;
    }

    /**
     * 列出 FtcDashboard 会注册的全部 URL。
     *
     * <p>与 {@code FtcDashboard.addAssetWebHandlers} 同一套规则：递归 {@code dash} 资产
     * 目录，{@code list()} 返回空数组即代表「这是文件」，URL 为 {@code "/" + 资产路径}；
     * 另外它会把 {@code "/dash"}、{@code "/dash/"} 两个入口都指到 {@code dash/index.html}。
     */
    private static List<String> collectAssetPaths(AssetManager assets) {
        List<String> paths = new ArrayList<>();
        paths.add("/dash");
        paths.add("/dash/");
        collect(assets, "dash", paths);
        return paths;
    }

    private static void collect(AssetManager assets, String assetPath, List<String> out) {
        String[] children;
        try {
            children = assets.list(assetPath);
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "列举资产目录失败: %s", assetPath);
            return;
        }
        if (children == null) {
            return;
        }
        if (children.length == 0) {
            // 空数组 = 文件（AssetManager 的约定），与 addAssetWebHandlers 一致。
            out.add("/" + assetPath);
            return;
        }
        for (String child : children) {
            collect(assets, assetPath + "/" + child, out);
        }
    }

    /**
     * 按资产路径决定缓存策略。
     *
     * <p>Vite 产物命名是 {@code 名字.<8 位十六进制 content hash>.<扩展名>}，如
     * {@code index.e7c07ccc.js}、{@code add.e46869f2.svg}；而 {@code index.html} 与
     * {@code public/} 下原样拷贝的文件（如 {@code decode.webp}）不带哈希。
     */
    private static String cacheControlFor(String url) {
        if (url.endsWith(".html") || "/dash".equals(url) || "/dash/".equals(url)) {
            return CACHE_CONTROL_NO_STORE;
        }
        if (hasContentHash(url)) {
            return CACHE_CONTROL_IMMUTABLE;
        }
        return CACHE_CONTROL_REVALIDATE;
    }

    /** 路径里是否含一段 8 位十六进制（Vite 的 content hash 形态）。 */
    private static boolean hasContentHash(String url) {
        String name = url.startsWith("/") ? url.substring(1) : url;
        if (name.startsWith("dash/")) {
            name = name.substring("dash/".length());
        }
        // 只看文件名部分：把目录段排除，避免目录名里的十六进制造成误判。
        int slash = name.lastIndexOf('/');
        String file = slash >= 0 ? name.substring(slash + 1) : name;
        for (String segment : file.split("\\.")) {
            if (segment.length() == 8 && isHex(segment)) {
                return true;
            }
        }
        return false;
    }

    private static boolean isHex(String s) {
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            boolean hex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
            if (!hex) {
                return false;
            }
        }
        return true;
    }

    /**
     * 包装 SDK 的原处理器：照常取响应，只补缓存头。
     *
     * <p>不自己取流、不自己判 MIME —— 那些逻辑留在 SDK 里，行为与原版逐字节相同。
     */
    private static final class CachingAssetHandler implements WebHandler {

        private final String url;
        private final String cacheControl;
        private volatile WebHandler delegate;

        CachingAssetHandler(String url, String cacheControl, WebHandler delegate) {
            this.url = url;
            this.cacheControl = cacheControl;
            this.delegate = delegate;
        }

        void setDelegate(WebHandler delegate) {
            this.delegate = delegate;
        }

        @Override
        public NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session)
                throws IOException, NanoHTTPD.ResponseException {
            WebHandler target = delegate;
            if (target == null) {
                // 理论上不会走到：ensureWrapper 只在原处理器存在时才装上包装。
                RobotLog.ee(TAG, "没有可委托的处理器: %s", url);
                return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND,
                        NanoHTTPD.MIME_PLAINTEXT, "");
            }
            NanoHTTPD.Response response = target.getResponse(session);
            if (response != null) {
                // NanoHTTPD 的响应头是 Map，同名只能有一份，所以每种只加一次。
                response.addHeader("Cache-Control", cacheControl);
                if (!CACHE_CONTROL_IMMUTABLE.equals(cacheControl)) {
                    // 老浏览器 / 中间代理兜底。
                    response.addHeader("Pragma", "no-cache");
                    response.addHeader("Expires", "0");
                }
            }
            return response;
        }
    }
}
