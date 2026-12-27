package org.firstinspires.ftc.teamcode.OpModes.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.acmerobotics.dashboard.DashboardCore;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.Mutex;
import com.acmerobotics.dashboard.SendFun;
import com.acmerobotics.dashboard.SocketHandler;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.config.variable.ConfigVariable;
import com.acmerobotics.dashboard.config.variable.CustomVariable;
import com.acmerobotics.dashboard.message.Message;
import com.acmerobotics.dashboard.message.MessageType;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * 临时诊断用 OpMode：验证 Dashboard 热调参链路。
 *
 * <p>观测点：
 * <ul>
 *   <li>手动：在 Dashboard 的 Config 页展开 {@code DashConfigProbe}，修改 {@code dashProbe}
 *       并回车，观察 {@code probeField} 与 {@code treeValue}；</li>
 *   <li>自动：init 时绕过前端直接把一条 SAVE_CONFIG 注入 {@code DashboardCore}，
 *       修改 {@code dashSelfTest}，验证服务端 update 链路本身是否正常；</li>
 *   <li>抓包：反射替换已连接客户端的 {@code SocketHandler}，记录消息类型、
 *       SAVE_CONFIG 原文以及处理时抛出的异常。</li>
 * </ul>
 */
@Config
@Disabled
@TeleOp(name = "DashConfigProbe", group = "Tuning")
public class DashConfigProbe extends OpMode {

    /** 探针字段：在 Dashboard 中修改它，观察遥测是否跟随。 */
    public static double dashProbe = 0.5;

    /** 自测字段：init 时通过核心链路直接注入 0.75。 */
    public static double dashSelfTest = 0.5;

    private static final AtomicInteger saveMsgCount = new AtomicInteger();
    private static volatile String lastMsgType = "-";
    private static volatile String lastSaveJson = "-";
    private static volatile String lastException = "-";
    private static volatile int wrappedClients = 0;
    private static volatile String wrapError = "-";
    private static volatile String selfTestResult = "pending";
    private static volatile String classDiag = "-";
    private static volatile String fieldDiag = "-";

    private static String loaderDesc(ClassLoader cl) {
        if (cl == null) {
            return "boot";
        }
        String name = cl.getClass().getSimpleName();
        if (name == null || name.isEmpty()) {
            name = cl.getClass().getName();
        }
        return name + "@" + Integer.toHexString(System.identityHashCode(cl));
    }

    /** 检查配置树里 DashConfigProbe 叶子节点的 FieldProvider 指向的到底是哪个 Class/Field。 */
    private static String inspectTreeLeaf(CustomVariable rootVar, String clsName, String fieldName) {
        ConfigVariable<?> clsVar = rootVar.getVariable(clsName);
        if (!(clsVar instanceof CustomVariable)) {
            return clsVar == null ? "clsVar=null" : "clsVar=" + clsVar.getClass().getSimpleName();
        }
        ConfigVariable<?> leaf = ((CustomVariable) clsVar).getVariable(fieldName);
        if (leaf == null) {
            return "leaf=null";
        }
        try {
            Field providerField = leaf.getClass().getDeclaredField("provider");
            providerField.setAccessible(true);
            Object provider = providerField.get(leaf);
            if (provider == null) {
                return "provider=null";
            }
            Field fieldField = provider.getClass().getDeclaredField("field");
            fieldField.setAccessible(true);
            Field field = (Field) fieldField.get(provider);
            if (field == null) {
                return "field=null";
            }
            Class<?> decl = field.getDeclaringClass();
            Field own = DashConfigProbe.class.getDeclaredField(fieldName);
            return "declSame=" + (decl == DashConfigProbe.class)
                    + " fieldSame=" + (field == own)
                    + " declLoader=" + loaderDesc(decl.getClassLoader())
                    + " fieldVal=" + field.get(null);
        } catch (Throwable t) {
            return "err:" + t.getClass().getSimpleName() + ":" + t.getMessage();
        }
    }

    private static final class SpyHandler implements SocketHandler {
        private final SocketHandler delegate;

        SpyHandler(SocketHandler delegate) {
            this.delegate = delegate;
        }

        @Override
        public void onOpen() {
            delegate.onOpen();
        }

        @Override
        public void onClose() {
            delegate.onClose();
        }

        @Override
        public boolean onMessage(Message message) {
            try {
                String type = (message == null || message.getType() == null)
                        ? "null" : message.getType().name();
                lastMsgType = type;
                if (message != null && message.getType() == MessageType.SAVE_CONFIG) {
                    int n = saveMsgCount.incrementAndGet();
                    String json = DashboardCore.GSON.toJson(message);
                    String oneLine = json.replace("\n", " ");
                    if (oneLine.length() > 200) {
                        oneLine = oneLine.substring(0, 200) + "...";
                    }
                    lastSaveJson = "#" + n + " " + oneLine;
                }
                return delegate.onMessage(message);
            } catch (Throwable t) {
                lastException = t.getClass().getSimpleName() + ": " + t.getMessage();
                if (t instanceof RuntimeException) {
                    throw (RuntimeException) t;
                }
                if (t instanceof Error) {
                    throw (Error) t;
                }
                throw new RuntimeException(t);
            }
        }
    }

    private static Object readField(Object target, Class<?> cls, String name) throws Exception {
        Field f = cls.getDeclaredField(name);
        f.setAccessible(true);
        return f.get(target);
    }

    private static Object readMutexObj(Object mutex) throws Exception {
        synchronized (mutex) {
            return readField(mutex, Mutex.class, "obj");
        }
    }

    @Override
    public void init() {
        FtcDashboard dash = FtcDashboard.getInstance();
        String probeName = DashConfigProbe.class.getName();
        try {
            Class<?> viaDash = Class.forName(probeName, false, FtcDashboard.class.getClassLoader());
            classDiag = "probe=" + loaderDesc(DashConfigProbe.class.getClassLoader())
                    + " dash=" + loaderDesc(FtcDashboard.class.getClassLoader())
                    + " opMode=" + loaderDesc(OpMode.class.getClassLoader())
                    + " viaDashSame=" + (viaDash == DashConfigProbe.class)
                    + " probeCodeSrc=" + String.valueOf(DashConfigProbe.class.getProtectionDomain() == null
                            ? "-" : String.valueOf(DashConfigProbe.class.getProtectionDomain().getCodeSource() == null
                                    ? "-" : DashConfigProbe.class.getProtectionDomain().getCodeSource().getLocation()));
        } catch (Throwable t) {
            classDiag = "err:" + t.getClass().getSimpleName() + ":" + t.getMessage();
        }
        if (dash == null) {
            selfTestResult = "dashboard=null";
            return;
        }
        try {
            DashboardCore core = (DashboardCore) readField(dash, FtcDashboard.class, "core");
            String json = "{\"type\":\"SAVE_CONFIG\",\"configDiff\":{\"__type\":\"custom\","
                    + "\"__value\":{\"DashConfigProbe\":{\"__type\":\"custom\",\"__value\":{"
                    + "\"dashSelfTest\":{\"__type\":\"double\",\"__value\":0.75}}}}}}";
            Message msg = DashboardCore.GSON.fromJson(json, Message.class);
            if (msg == null) {
                selfTestResult = "parsed=null";
            } else {
                SocketHandler sh = core.newSocket(new SendFun() {
                    @Override
                    public void send(Message m) {
                    }
                });
                boolean handled = sh.onMessage(msg);
                selfTestResult = "handled=" + handled + " type=" + msg.getType()
                        + " field=" + dashSelfTest;
            }
        } catch (Throwable t) {
            selfTestResult = t.getClass().getSimpleName() + ": " + t.getMessage();
        }
        telemetry.addLine("DashConfigProbe init: selfTest=" + selfTestResult);
        telemetry.update();
    }

    @Override
    public void loop() {
        FtcDashboard dash = FtcDashboard.getInstance();
        boolean enabled = dash != null && dash.isEnabled();
        int clients = -1;
        boolean serverAlive = false;
        String treeProbe = "-";
        try {
            Object coreObj = readField(dash, FtcDashboard.class, "core");
            Method clientCount = DashboardCore.class.getMethod("clientCount");
            clients = (Integer) clientCount.invoke(coreObj);

            Object server = readField(dash, FtcDashboard.class, "server");
            serverAlive = (Boolean) server.getClass().getMethod("isAlive").invoke(server);

            // 读取配置树里的 dashProbe 值（VALUE 字段由树内反射写入）
            try {
                Object cfgMutex = readField(coreObj, DashboardCore.class, "configRoot");
                Object rootObj = readMutexObj(cfgMutex);
                if (rootObj instanceof CustomVariable) {
                    CustomVariable rootVar = (CustomVariable) rootObj;
                    ConfigVariable<?> clsVar = rootVar.getVariable("DashConfigProbe");
                    if (clsVar instanceof CustomVariable) {
                        ConfigVariable<?> leaf = ((CustomVariable) clsVar).getVariable("dashProbe");
                        if (leaf != null) {
                            treeProbe = String.valueOf(leaf.getValue());
                        }
                    }
                    fieldDiag = "probe:" + inspectTreeLeaf(rootVar, "DashConfigProbe", "dashProbe")
                            + " | self:" + inspectTreeLeaf(rootVar, "DashConfigProbe", "dashSelfTest");
                }
            } catch (Throwable t) {
                treeProbe = "err:" + t.getClass().getSimpleName();
                fieldDiag = "err:" + t.getClass().getSimpleName() + ":" + t.getMessage();
            }

            // 包装 SocketHandler，抓取前端下发的消息
            try {
                Object socketsMutex = readField(coreObj, DashboardCore.class, "sockets");
                Object socketsObj = readMutexObj(socketsMutex);
                if (socketsObj instanceof List) {
                    List<?> snapshot;
                    synchronized (socketsMutex) {
                        snapshot = new ArrayList<>((List<?>) socketsObj);
                    }
                    int wrapped = 0;
                    for (Object sendFun : snapshot) {
                        Field shField = sendFun.getClass().getDeclaredField("sh");
                        shField.setAccessible(true);
                        Object cur = shField.get(sendFun);
                        if (cur instanceof SpyHandler) {
                            wrapped++;
                            continue;
                        }
                        if (cur instanceof SocketHandler) {
                            shField.set(sendFun, new SpyHandler((SocketHandler) cur));
                            wrapped++;
                        }
                    }
                    wrappedClients = wrapped;
                }
            } catch (Throwable t) {
                wrapError = t.getClass().getSimpleName() + ": " + t.getMessage();
            }
        } catch (Throwable t) {
            wrapError = "outer:" + t.getClass().getSimpleName() + ": " + t.getMessage();
        }

        telemetry.addData("dbg enabled", enabled);
        telemetry.addData("dbg ws alive", serverAlive);
        telemetry.addData("dbg clients", clients);
        telemetry.addData("dbg wrapped", wrappedClients);
        telemetry.addData("dbg wrapErr", wrapError);
        telemetry.addData("dbg lastMsgType", lastMsgType);
        telemetry.addData("dbg saveCount", saveMsgCount.get());
        telemetry.addData("dbg lastException", lastException);
        telemetry.addData("dbg probeField", dashProbe);
        telemetry.addData("dbg treeValue", treeProbe);
        telemetry.addData("dbg selfTest(srv)", selfTestResult);
        telemetry.addData("dbg selfTestField", dashSelfTest);
        telemetry.addData("dbg lastSaveJson", lastSaveJson);
        telemetry.addData("dbg classDiag", classDiag);
        telemetry.addData("dbg fieldDiag", fieldDiag);
        telemetry.update();

        if (dash != null) {
            TelemetryPacket p = new TelemetryPacket();
            p.put("dbg_enabled", enabled);
            p.put("dbg_ws_alive", serverAlive);
            p.put("dbg_clients", clients);
            p.put("dbg_probe_field", dashProbe);
            p.put("dbg_tree_value", treeProbe);
            p.put("dbg_save_count", saveMsgCount.get());
            p.put("dbg_last_msg_type", lastMsgType);
            p.put("dbg_wrap_error", wrapError);
            p.put("dbg_last_exception", lastException);
            p.put("dbg_selftest", selfTestResult);
            p.put("dbg_class_diag", classDiag);
            p.put("dbg_field_diag", fieldDiag);
            dash.sendTelemetryPacket(p);
        }
    }
}
