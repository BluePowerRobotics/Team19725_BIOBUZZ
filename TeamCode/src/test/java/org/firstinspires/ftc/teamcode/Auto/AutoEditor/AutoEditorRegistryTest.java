package org.firstinspires.ftc.teamcode.Auto.AutoEditor;

import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/**
 * CONTRACT §3.1 的「防漏」测试（README §3.1 明确要求：不用 DexFile 扫描，用 JUnit 断言）。
 *
 * <p>三条硬性约束：</p>
 * <ol>
 *   <li>注册表里每个 spec 的 {@code factory} 非空 —— 否则 UI 点了没反应。</li>
 *   <li>action id 唯一 —— 重复 id 会让 {@code registry.get} 拿到随机一个。</li>
 *   <li>每个参数都有默认值 —— 否则新建节点时前端拿不到初值。</li>
 * </ol>
 *
 * <p>再加一条覆盖性检查：{@code Auto/AutoFullFeatured/AutoActions/} 目录下每个
 * {@code implements Action} 的类名，都必须出现在某个 spec 的 {@code impl} 里。
 * 用文件路径扫描（{@code java.io.File}），不用 DexFile —— 单测 JVM 里没有 Android 运行时。</p>
 */
public class AutoEditorRegistryTest {

    /** 源码根目录：TeamCode/src/main/java。 */
    private static File sourceRoot() {
        // 单测的工作目录是 TeamCode/（Gradle 默认），向上兼容几种常见起点
        String[] candidates = new String[]{
                "src/main/java",
                "TeamCode/src/main/java",
                "../TeamCode/src/main/java",
        };
        for (int i = 0; i < candidates.length; i++) {
            File dir = new File(candidates[i]);
            if (dir.isDirectory()) {
                return dir;
            }
        }
        return new File(candidates[0]);
    }

    private static File autoActionsDir() {
        return new File(sourceRoot(),
                "org/firstinspires/ftc/teamcode/Auto/AutoFullFeatured/AutoActions");
    }

    /**
     * AutoEditor 自己的 action 目录（{@code PreloadAction} / {@code ShovelAction} /
     * {@code PreloadingAction} / {@code CycleEndAction} 在这里）。
     *
     * <p>这些类是 auto-editor 新加的，不在 {@code AutoFullFeatured/AutoActions} 里，
     * 所以覆盖性扫描必须把两个目录都扫一遍 —— 否则新写的 action 忘了注册，
     * 网页调色板里就是没有它，而测试仍然全绿。</p>
     */
    private static File autoEditorActionsDir() {
        return new File(sourceRoot(),
                "org/firstinspires/ftc/teamcode/Auto/AutoEditor/actions");
    }

    // ==================== 基本约束 ====================

    @Test
    public void everySpecHasFactory() {
        AutoActionRegistry registry = AutoActionRegistry.getInstance();
        List<ActionSpec> specs = registry.all();
        assertFalse("注册表不能为空", specs.isEmpty());
        for (int i = 0; i < specs.size(); i++) {
            ActionSpec spec = specs.get(i);
            assertNotNull("spec 不能为 null（下标 " + i + "）", spec);
            assertNotNull("spec.id 不能为空", spec.id);
            assertFalse("spec.id 不能是空串", spec.id.isEmpty());
            assertNotNull("spec " + spec.id + " 的 factory 不能为 null", spec.factory);
            assertTrue("spec " + spec.id + " 必须可用", spec.isUsable());
        }
    }

    @Test
    public void actionIdsAreUnique() {
        List<ActionSpec> specs = AutoActionRegistry.getInstance().all();
        Set<String> seen = new HashSet<String>();
        for (int i = 0; i < specs.size(); i++) {
            String id = specs.get(i).id;
            if (!seen.add(id)) {
                fail("action id 重复: " + id);
            }
        }
    }

    @Test
    public void everyParamHasDefault() {
        List<ActionSpec> specs = AutoActionRegistry.getInstance().all();
        for (int i = 0; i < specs.size(); i++) {
            ActionSpec spec = specs.get(i);
            for (int j = 0; j < spec.params.size(); j++) {
                ActionSpec.ParamSpec param = spec.params.get(j);
                assertNotNull("spec " + spec.id + " 的参数 key 不能为空", param.key);
                assertFalse("spec " + spec.id + " 的参数 key 不能是空串", param.key.isEmpty());
                assertTrue("spec " + spec.id + " 的参数 " + param.key + " 必须有默认值",
                        param.hasDefault());
            }
        }
    }

    @Test
    public void everySpecHasCategoryAndDuration() {
        List<ActionSpec> specs = AutoActionRegistry.getInstance().all();
        Set<String> categories = new HashSet<String>();
        categories.add(AutoActionRegistry.CAT_SHOOT);
        categories.add(AutoActionRegistry.CAT_MOTION);
        categories.add(AutoActionRegistry.CAT_INTAKE);
        categories.add(AutoActionRegistry.CAT_SYSTEM);
        for (int i = 0; i < specs.size(); i++) {
            ActionSpec spec = specs.get(i);
            assertNotNull("spec " + spec.id + " 的 category 不能为空", spec.category);
            assertTrue("spec " + spec.id + " 的 category 必须是已知分类: " + spec.category,
                    categories.contains(spec.category));
            assertNotNull("spec " + spec.id + " 的 durationKind 不能为空", spec.durationKind);
            assertNotNull("spec " + spec.id + " 的 impl 不能为空", spec.impl);
            assertFalse("spec " + spec.id + " 的 impl 不能是空串", spec.impl.isEmpty());
        }
    }

    /** CONTRACT §2 要求的 4 个分类必须都出现在 schema 里。 */
    @Test
    public void schemaHasAllCategories() {
        Json.Value json = AutoActionRegistry.getInstance().toJson();
        assertTrue("toJson 必须是 object", json.isObject());
        assertTrue("schema 必须有 version", json.has("version"));
        assertTrue("schema 必须有 categories", json.has("categories"));
        assertTrue("schema 必须有 actions", json.has("actions"));
        assertTrue("categories 必须是数组", json.get("categories").isArray());
        assertTrue("actions 必须是数组", json.get("actions").isArray());
        assertTrue("categories 至少 4 个", json.get("categories").size() >= 4);
        assertTrue("actions 至少 10 个", json.get("actions").size() >= 10);
    }

    // ==================== 覆盖性：源码目录扫描 ====================

    /**
     * {@code AutoActions/} 下每个 {@code implements Action} 的类都必须注册过。
     *
     * <p>用源码文本扫描而不是反射：单测 JVM 里 Android 类（HardwareMap 等）不一定能加载，
     * 而且 README §3.1 明确否掉了 DexFile 方案。</p>
     */
    @Test
    public void everyActionClassIsRegistered() {
        File dir = autoActionsDir();
        assertTrue("找不到 AutoActions 目录: " + dir.getAbsolutePath(), dir.isDirectory());

        List<File> sources = new ArrayList<File>();
        collectJavaFiles(dir, sources);
        // AutoEditor 自己的 action（飞轮预载 / 铲子升降 / 循环收尾）也要纳入覆盖
        File editorDir = autoEditorActionsDir();
        if (editorDir.isDirectory()) {
            collectJavaFiles(editorDir, sources);
        }
        assertFalse("AutoActions 目录下没有 .java", sources.isEmpty());

        // 注册表里出现过的简单类名
        Set<String> registered = new HashSet<String>();
        List<ActionSpec> specs = AutoActionRegistry.getInstance().all();
        for (int i = 0; i < specs.size(); i++) {
            String impl = specs.get(i).impl;
            if (impl == null) {
                continue;
            }
            int dot = impl.lastIndexOf('.');
            registered.add(dot < 0 ? impl : impl.substring(dot + 1));
        }

        List<String> missing = new ArrayList<String>();
        List<String> checked = new ArrayList<String>();
        for (int i = 0; i < sources.size(); i++) {
            File file = sources.get(i);
            String text = readFile(file);
            if (text == null) {
                continue;
            }
            String className = stripExtension(file.getName());
            if (!implementsAction(text)) {
                continue;
            }
            // 抽象基类/接口不要求注册（HiveRouteAction 就是 abstract）
            if (isAbstract(text)) {
                continue;
            }
            // 装饰器不进调色板：它不是可编排的 action，
            // 而是给别的 action 套一层（注册表内部 new 出来用），套在外面由用户选参数控制。
            if (isDecorator(className)) {
                continue;
            }
            checked.add(className);
            if (!registered.contains(className)) {
                missing.add(className + "  (" + file.getName() + ")");
            }
        }

        assertFalse("没扫描到任何 implements Action 的类，测试本身失效了", checked.isEmpty());
        if (!missing.isEmpty()) {
            StringBuilder builder = new StringBuilder("以下 Action 类没有在 AutoActionRegistry 里注册：\n");
            for (int i = 0; i < missing.size(); i++) {
                builder.append("  - ").append(missing.get(i)).append('\n');
            }
            builder.append("已注册 ").append(registered.size()).append(" 个：").append(registered);
            fail(builder.toString());
        }
    }

    /** 目录下的实现类数不能少于注册表里的 action 数（防漏的另一面）。 */
    @Test
    public void registryCoversAtLeastTenActions() {
        List<ActionSpec> specs = AutoActionRegistry.getInstance().all();
        assertTrue("CONTRACT 要求至少注册 10 个 action，实际 " + specs.size(),
                specs.size() >= 10);
        List<String> ids = AutoActionRegistry.getInstance().ids();
        assertTrue("ids() 与 all() 数量必须一致", ids.size() == specs.size());
    }

    // ==================== 参数解析的冒烟测试 ====================

    /** 表达式参数能走通：{@code "=@prev.shots - 1"} 在无信号时给出 NaN 但不抛异常。 */
    @Test
    public void expressionParamsDoNotThrow() {
        AutoActionRegistry registry = AutoActionRegistry.getInstance();
        ActionSpec spec = registry.get("intake.eat");
        assertNotNull("intake.eat 必须注册", spec);

        Map<String, String> raw = new java.util.LinkedHashMap<String, String>();
        raw.put("durationMs", "=1000 + 500");
        ParsedParams params = ParsedParams.of(spec, raw);
        assertTrue("表达式应求值为 1500", params.getLong("durationMs", -1L) == 1500L);
    }

    /** 缺省参数回落到 spec 默认值。 */
    @Test
    public void missingParamFallsBackToDefault() {
        AutoActionRegistry registry = AutoActionRegistry.getInstance();
        ActionSpec spec = registry.get("intake.eat");
        assertNotNull(spec);
        ParsedParams params = ParsedParams.of(spec,
                new java.util.LinkedHashMap<String, String>());
        assertTrue("缺省应回落到 2500", params.getLong("durationMs", -1L) == 2500L);
    }

    // ==================== 文件工具 ====================

    private static void collectJavaFiles(File dir, List<File> out) {
        File[] files = dir.listFiles();
        if (files == null) {
            return;
        }
        java.util.Arrays.sort(files);
        for (int i = 0; i < files.length; i++) {
            File file = files[i];
            if (file.isDirectory()) {
                collectJavaFiles(file, out);
            } else if (file.getName().endsWith(".java")) {
                out.add(file);
            }
        }
    }

    /** 源码里是否出现 {@code implements ... Action}（排除 implements ActionListener 之类）。 */
    private static boolean implementsAction(String text) {
        int index = 0;
        while (true) {
            int found = text.indexOf("implements", index);
            if (found < 0) {
                return false;
            }
            int end = text.indexOf('{', found);
            if (end < 0) {
                end = Math.min(text.length(), found + 400);
            }
            String clause = text.substring(found + "implements".length(), end);
            // 去掉注释，避免 "// implements Action" 误判
            if (containsActionToken(clause)) {
                return true;
            }
            index = found + "implements".length();
        }
    }

    private static boolean containsActionToken(String clause) {
        int index = 0;
        while (true) {
            int found = clause.indexOf("Action", index);
            if (found < 0) {
                return false;
            }
            int before = found - 1;
            int after = found + "Action".length();
            boolean boundaryBefore = before < 0
                    || !Character.isJavaIdentifierPart(clause.charAt(before));
            boolean boundaryAfter = after >= clause.length()
                    || !Character.isJavaIdentifierPart(clause.charAt(after));
            if (boundaryBefore && boundaryAfter) {
                return true;
            }
            index = after;
        }
    }

    private static boolean isAbstract(String text) {
        // 只看类型声明行附近的 abstract
        int index = text.indexOf("abstract");
        if (index < 0) {
            return false;
        }
        int classIndex = text.indexOf("class ");
        return classIndex < 0 || index < classIndex;
    }

    /**
     * 装饰器是否属于「不需要独立注册」的少数。
     *
     * <p>{@code PreloadingAction} 包装另一个 Action 并每帧额外调
     * {@code turret.updateAutoAssist()}，由 {@code motion.*} 的 {@code preload} 布尔参数
     * 决定套不套 —— 它本身不是用户能从调色板拖出来的动作。</p>
     */
    private static boolean isDecorator(String className) {
        return "PreloadingAction".equals(className);
    }

    private static String stripExtension(String fileName) {
        int dot = fileName.lastIndexOf('.');
        return dot < 0 ? fileName : fileName.substring(0, dot);
    }

    private static String readFile(File file) {
        java.io.InputStream stream = null;
        try {
            stream = new java.io.FileInputStream(file);
            byte[] buffer = new byte[(int) Math.min(file.length() + 16L, 1 << 20)];
            int total = 0;
            int read;
            while (total < buffer.length && (read = stream.read(buffer, total,
                    buffer.length - total)) > 0) {
                total += read;
            }
            return new String(buffer, 0, total, java.nio.charset.StandardCharsets.UTF_8);
        } catch (java.io.IOException e) {
            return null;
        } finally {
            if (stream != null) {
                try {
                    stream.close();
                } catch (java.io.IOException ignored) {
                    // 忽略
                }
            }
        }
    }
}
