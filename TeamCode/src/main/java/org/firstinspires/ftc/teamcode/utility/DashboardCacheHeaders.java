package org.firstinspires.ftc.teamcode.utility;

import android.content.Context;
import android.content.res.AssetManager;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;
import org.firstinspires.ftc.robotserver.internal.webserver.MimeTypesUtil;

import java.io.IOException;
import java.io.InputStream;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicBoolean;

import fi.iki.elonen.NanoHTTPD;
import fi.iki.elonen.NanoWSD;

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
 *
 * <h2>顺带修掉「页面能打开、但显示未连接」</h2>
 * FtcDashboard 的 WebSocket 服务器（8000）只在实例构造时 bind 一次，失败后没有任何重试，
 * 页面表现就是「未连接 + 无法启停 OpMode」。本类在同一个钩子里检查该服务器的监听线程
 * 是否存活，未存活时只重启那个 NanoWSD（不替换 FtcDashboard 实例），
 * 详见 {@link #restartDashboardWebSocketIfDown()}。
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

    /** Dashboard 前端写死连接的 WebSocket 端口（FtcDashboard 内部的 NanoWSD）。 */
    private static final int DASHBOARD_WS_PORT = 8000;
    /** 重启尝试次数：覆盖「上一个进程刚退出、端口还没完全释放」的短暂窗口。 */
    private static final int WS_RESTART_ATTEMPTS = 3;
    /** 两次重启尝试之间的间隔（毫秒）。 */
    private static final long WS_RESTART_DELAY_MS = 200L;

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
        // 先确保 FtcDashboard 已启动、且 /dash 已注册，再包装缓存头。
        //
        // 根因：/dash 只有 FtcDashboard.attachWebServer() 会注册，而它开头是
        //   if (instance != null) { instance.internalAttachWebServer(...); }
        // 若此刻 instance 仍为 null，它会静默跳过，/dash 就永远不会进
        // RobotWebHandlerManager 的 handlerMap；请求于是落到 SDK 的静态资源兜底
        // 处理器 ServeAsset，后者用路径 "dash"（没有扩展名）推不出 MIME，
        // 返回 500 并在日志打印 "Mime type unknown: uri='/dash' path='dash'"。
        //
        // instance 本该由 FtcDashboard.start()（@OnCreate，在 Activity.onCreate 里调用）
        // 创建；一旦该钩子因类扫描/权限等原因没被执行，registrar 阶段就会空转。
        // start() 内部有 `if (instance == null)` 保护，attachWebServer() 重复注册只是覆盖，
        // 两者都是幂等的，因此这里主动补一次，使 /dash 的注册不再依赖 @OnCreate 钩子。
        try {
            FtcDashboard.start(context);
            // 8000 起不来时页面能开但一直显示"未连接"，这里顺手自愈（只重启 NanoWSD，不换实例）。
            restartDashboardWebSocketIfDown();
            FtcDashboard.attachWebServer(context, manager);
        } catch (Throwable t) {
            // 这里最常见的失败是某个 @Config 类静态初始化抛异常（如构造了退化多边形），
            // 它会被包装成 ExceptionInInitializerError 中断 FtcDashboard 构造，
            // 连带 /dash 与 8000 一起失效。必须打完整栈，才能定位到具体是哪个类。
            RobotLog.ee(TAG, t, "提前启动 dashboard 失败（检查 @Config 类的静态初始化）");
        }
        try {
            AssetManager assets = context.getAssets();
            List<String> paths = collectAssetPaths(assets);
            // 兜底：attachWebServer 内部还有一处静默 return ——
            //   Activity activity = AppUtil.getInstance().getActivity();
            //   if (activity == null) return;
            // 命中时 /dash 和它引用的所有资源都不会注册。这里直接按 assets/dash
            // 把仍然缺的 URL 补上，页面不再依赖 FtcDashboard 的内部状态。
            int added = registerMissingAssetHandlers(assets, manager, paths);
            if (added > 0) {
                RobotLog.ii(TAG, "补充注册 %d 个 dashboard 资源处理器", added);
            }
            if (manager.getRegistered("/dash") == null) {
                // 注册失败时页面必然打不开，留一条明确的日志，避免只能看到兜底处理器的 MIME 报错。
                RobotLog.ee(TAG, "/dash 仍未注册，dashboard 页面将不可用");
            }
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
     * 给还没有处理器的 URL 注册一个「直接读 assets/dash」的静态处理器。
     *
     * <p>只补缺口，不覆盖任何已注册的处理器：FtcDashboard 正常装上时本方法什么都不做，
     * 缓存头仍由 {@link CachingAssetHandler} 包装原处理器完成。
     *
     * @return 本次新增的处理器个数
     */
    private static int registerMissingAssetHandlers(AssetManager assets, WebHandlerManager manager,
                                                    List<String> paths) {
        int added = 0;
        for (String url : paths) {
            if (manager.getRegistered(url) != null) {
                continue;
            }
            String assetPath = assetPathFor(url);
            try {
                // 只给真实存在的资产注册：assets/dash 不存在时保持 SDK 原有回落行为。
                assets.open(assetPath).close();
            } catch (IOException e) {
                continue;
            }
            manager.register(url, new StaticAssetHandler(assets, assetPath,
                    mimeTypeFor(assetPath), cacheControlFor(url)));
            added++;
        }
        return added;
    }

    /** {@code /dash}、{@code /dash/} 指向 index.html，其余 URL 去掉前导斜杠即资产路径。 */
    private static String assetPathFor(String url) {
        if ("/dash".equals(url) || "/dash/".equals(url)) {
            return "dash/index.html";
        }
        return url.startsWith("/") ? url.substring(1) : url;
    }

    /**
     * MIME 判定沿用 SDK 自己的表，保证与 FtcDashboard 原处理器逐字节一致；
     * SDK 表里没有的扩展名（如 Vite 可能产出的 .webp）单独兜底。
     */
    private static String mimeTypeFor(String assetPath) {
        String mimeType = MimeTypesUtil.determineMimeType(assetPath);
        if (mimeType != null) {
            return mimeType;
        }
        return assetPath.endsWith(".webp") ? "image/webp" : "application/octet-stream";
    }

    /**
     * 检查 8000 端口的 WebSocket 服务器是否存活，未存活就把它重新拉起来。
     *
     * <h3>为什么需要</h3>
     * FtcDashboard 0.5.1 只在构造函数里 bind 一次：
     * <pre>
     *   try {
     *       server.start();
     *   } catch (IOException e) {
     *       RobotLog.logStackTrace(e);   // 只打栈，不重试、也不记录失败状态
     *   }
     * </pre>
     * 端口若被上一次运行残留的 socket / 其它进程占住，这次 bind 就永久失败：8080 的页面
     * 照常能打开，但前端连 8000 永远失败，界面表现为"未连接"，且无法 Init/Start OpMode，
     * DS 上通常没有任何报错。
     *
     * <h3>为什么不调用 {@code FtcDashboard.stop()} + {@code start()}</h3>
     * <ul>
     *   <li>{@code stop()} 有 {@code FtcRobotControllerWatchdogService.isLaunchActivity} 守卫，
     *       以硬件挂载方式启动时会直接 return，根本重启不了；</li>
     *   <li>它还会走 {@code disable()}，把 SharedPreferences 里的 {@code autoEnable} 改成
     *       {@code false}，下次开机 dashboard 直接是关闭状态；</li>
     *   <li>整个实例被替换后，已经构造好的 {@code MultipleTelemetry} 等对象仍指向旧实例，
     *       遥测会静默丢失。</li>
     * </ul>
     *
     * <p>因此这里只反射取出私有的 {@code server} 字段（NanoWSD）单独重试 bind ——
     * 实例、事件循环、遥测引用、autoEnable 全都不动。NanoHTTPD 2.3.1 的 {@code start()}
     * 每次都会新建 ServerSocket 再 bind，可以对同一个对象重复调用；调用前先
     * {@code stop()} 清掉上一次 bind 失败留下的空壳 socket 与监听线程。
     */
    private static void restartDashboardWebSocketIfDown() {
        NanoWSD server = dashboardWebSocketServer();
        if (server == null) {
            return;
        }
        // isAlive() = wasStarted() && socket 未关闭 && 监听线程还活着。
        // bind 失败时监听线程已经结束，所以这里为 false —— 不需要真的去连 8000
        // （在主线程发起 socket 连接会触发 NetworkOnMainThreadException）。
        if (server.isAlive()) {
            return;
        }
        RobotLog.ww(TAG, "Dashboard WebSocket 服务器未存活，尝试重启 %d 端口", DASHBOARD_WS_PORT);
        for (int attempt = 1; attempt <= WS_RESTART_ATTEMPTS; attempt++) {
            if (restartDashboardWebSocketServer(server) && server.isAlive()) {
                RobotLog.ii(TAG, "Dashboard WebSocket 服务器已恢复监听 %d 端口（第 %d 次尝试）",
                        DASHBOARD_WS_PORT, attempt);
                return;
            }
            try {
                Thread.sleep(WS_RESTART_DELAY_MS);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        RobotLog.ee(TAG, "Dashboard WebSocket 服务器仍无法监听 %d 端口，页面将显示未连接",
                DASHBOARD_WS_PORT);
        // OpMode 结束后这条也会留在 DS 上，避免"页面能开但控制不了"没有任何提示。
        RobotLog.addGlobalWarningMessage(
                "Dashboard :" + DASHBOARD_WS_PORT + " not listening; restart the RC if needed.");
    }

    /**
     * 取出 {@link FtcDashboard} 实例内部那个监听 8000 的 {@code NanoWSD}。
     *
     * @return 服务器对象；实例未创建或字段不存在时返回 {@code null}
     */
    private static NanoWSD dashboardWebSocketServer() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard == null) {
            // 实例根本没建起来时重试 bind 毫无意义：8000 的 NanoWSD 属于该实例。
            // 典型原因见上面的 catch：某个 @Config 类静态初始化抛异常。
            RobotLog.ee(TAG, "FtcDashboard 实例未创建，%d 端口无法启动（检查 @Config 类静态初始化）",
                    DASHBOARD_WS_PORT);
            return null;
        }
        try {
            Field serverField = FtcDashboard.class.getDeclaredField("server");
            serverField.setAccessible(true);
            return (NanoWSD) serverField.get(dashboard);
        } catch (NoSuchFieldException e) {
            // dashboard AAR 升级后字段可能改名：只记录，不影响机器人其它功能。
            RobotLog.ee(TAG, e, "Dashboard 版本不匹配：找不到 NanoWSD 字段 server，无法恢复 %d 端口",
                    DASHBOARD_WS_PORT);
            return null;
        } catch (IllegalAccessException | RuntimeException e) {
            RobotLog.ww(TAG, "读取 Dashboard WebSocket 服务器失败: %s", e.toString());
            return null;
        }
    }

    /**
     * 对已经确认"未存活"的 NanoWSD 重新 {@code stop()} + {@code start()}。
     *
     * <p>NanoHTTPD 2.3.1 的 {@code start()} 每次都会新建 ServerSocket 再 bind，
     * 可以对同一个对象重复调用；先 {@code stop()} 清掉上一次 bind 失败留下的空壳
     * socket 与监听线程。
     *
     * @return 是否完成了这次调用（是否真正监听由调用方继续用 {@code isAlive()} 判断）
     */
    private static boolean restartDashboardWebSocketServer(NanoWSD server) {
        try {
            server.stop();
            server.start();
            return true;
        } catch (IOException | RuntimeException e) {
            RobotLog.ww(TAG, "%d 端口重新监听失败: %s", DASHBOARD_WS_PORT, e.toString());
            return false;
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
        if (current instanceof StaticAssetHandler) {
            // 兜底处理器自己就会发缓存头，再包一层会出现重复的 Cache-Control。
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
     * 不依赖 FtcDashboard 的静态处理器：直接从 APK 的 assets 读文件并返回。
     *
     * <p>只在 FtcDashboard 没把该 URL 注册上时使用，保证即使它的
     * {@code internalAttachWebServer} 静默返回，dashboard 页面也能正常打开。
     */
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
        public NanoHTTPD.Response getResponse(NanoHTTPD.IHTTPSession session) {
            if (session.getMethod() != NanoHTTPD.Method.GET) {
                return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND,
                        NanoHTTPD.MIME_PLAINTEXT, "");
            }
            InputStream inputStream;
            try {
                inputStream = assets.open(assetPath);
            } catch (IOException e) {
                return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND,
                        NanoHTTPD.MIME_PLAINTEXT, "");
            }
            NanoHTTPD.Response response = NanoHTTPD.newChunkedResponse(
                    NanoHTTPD.Response.Status.OK, mimeType, inputStream);
            response.addHeader("Cache-Control", cacheControl);
            if (!CACHE_CONTROL_IMMUTABLE.equals(cacheControl)) {
                response.addHeader("Pragma", "no-cache");
                response.addHeader("Expires", "0");
            }
            return response;
        }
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
