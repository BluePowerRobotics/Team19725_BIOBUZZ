package org.firstinspires.ftc.teamcode.Auto.Studio;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.params.RuntimeParams;
import org.junit.Test;

/** Tests for the three parameter apply modes of {@link RuntimeParams}. */
public class StudioRuntimeParamsTest {

    private static ParamSpec spec(String name, ParamSpec.Apply apply, Object def) {
        return new ParamSpec(name, ParamSpec.Type.NUMBER, def, 0.0, 100.0, null, null, null,
                apply, null, ParamSpec.Ref.NONE);
    }

    private static RuntimeParams params() {
        Map<String, ParamSpec> specs = new LinkedHashMap<>();
        specs.put("live", spec("live", ParamSpec.Apply.LIVE, 1.0));
        specs.put("next", spec("next", ParamSpec.Apply.NEXT_NODE, 2.0));
        specs.put("restart", spec("restart", ParamSpec.Apply.RESTART, 3.0));
        return new RuntimeParams(specs, null);
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> paramStatus(RuntimeParams p, String name) {
        Map<String, Object> status = p.status();
        for (Object o : (List<Object>) status.get("params")) {
            Map<String, Object> item = (Map<String, Object>) o;
            if (name.equals(item.get("name"))) {
                return item;
            }
        }
        throw new AssertionError("no status for " + name);
    }

    @Test
    public void defaultsAndOverridesAreNormalized() {
        Map<String, ParamSpec> specs = new LinkedHashMap<>();
        specs.put("n", spec("n", ParamSpec.Apply.LIVE, 1.0));
        Map<String, Object> overrides = new LinkedHashMap<>();
        overrides.put("n", 7);
        RuntimeParams p = new RuntimeParams(specs, overrides);
        assertEquals(7.0, p.currentValue("n"));
        assertEquals(7.0, p.currentValues().get("n"));
        assertThrows(IllegalArgumentException.class, () -> new RuntimeParams(specs, single("missing", 1)));
    }

    private static Map<String, Object> single(String key, Object value) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put(key, value);
        return m;
    }

    @Test
    public void liveParameterIsVisibleImmediately() {
        RuntimeParams p = params();
        p.set("live", 5.0);
        assertEquals(5.0, p.currentValue("live"));
        assertEquals(5.0, p.currentView().get("live"));
        assertEquals("applied", paramStatus(p, "live").get("state"));
        assertFalse(p.status().containsKey("restartRequired") && Boolean.TRUE.equals(p.status().get("restartRequired")));
    }

    @Test
    public void nextNodeParameterIsFrozenUntilNextNode() {
        RuntimeParams p = params();
        p.set("next", 8.0);
        // Still frozen for the running node, reported as pending.
        assertEquals(2.0, p.currentValue("next"));
        assertEquals(8.0, p.pendingNextValues().get("next"));
        Map<String, Object> item = paramStatus(p, "next");
        assertEquals("pending", item.get("state"));
        assertEquals(8.0, ((Number) item.get("pending")).doubleValue(), 0.0);

        p.beginNode();
        assertEquals(8.0, p.currentValue("next"));
        assertTrue(p.pendingNextValues().isEmpty());
        assertEquals("applied", paramStatus(p, "next").get("state"));
        assertEquals(8.0, p.currentValues().get("next"));
    }

    @Test
    public void nextNodePendingIsClearedWhenRevertedToSnapshot() {
        RuntimeParams p = params();
        p.set("next", 8.0);
        assertEquals(1, p.pendingNextValues().size());
        p.set("next", 2.0);
        assertTrue(p.pendingNextValues().isEmpty());
        assertEquals(2.0, p.currentValue("next"));
        assertEquals("applied", paramStatus(p, "next").get("state"));
    }

    @Test
    public void nextNodeChangingTwiceKeepsLastValue() {
        RuntimeParams p = params();
        p.set("next", 8.0);
        p.set("next", 9.0);
        assertEquals(9.0, p.pendingNextValues().get("next"));
        p.beginNode();
        assertEquals(9.0, p.currentValue("next"));
    }

    @Test
    public void restartParameterOnlyAppliesAfterRestart() {
        RuntimeParams p = params();
        p.set("restart", 9.0);
        assertEquals(3.0, p.currentValue("restart"));
        assertTrue(p.needsRestart());
        assertEquals(9.0, p.pendingRestartValues().get("restart"));
        Map<String, Object> item = paramStatus(p, "restart");
        assertEquals("needsRestart", item.get("state"));
        assertEquals(Boolean.TRUE, p.status().get("restartRequired"));

        // Starting a new node must not apply a restart-only parameter.
        p.beginNode();
        assertEquals(3.0, p.currentValue("restart"));
        assertTrue(p.needsRestart());

        p.restart();
        assertEquals(9.0, p.currentValue("restart"));
        assertFalse(p.needsRestart());
        assertEquals("applied", paramStatus(p, "restart").get("state"));
        assertEquals(Boolean.FALSE, p.status().get("restartRequired"));
    }

    @Test
    public void restartAlsoPromotesPendingNextNodeValues() {
        RuntimeParams p = params();
        p.set("next", 8.0);
        p.set("restart", 9.0);
        p.restart();
        assertEquals(8.0, p.currentValue("next"));
        assertEquals(9.0, p.currentValue("restart"));
        assertTrue(p.pendingNextValues().isEmpty());
        assertFalse(p.needsRestart());
    }

    @Test
    public void restartPendingIsClearedWhenRevertedToLatestValue() {
        RuntimeParams p = params();
        p.set("restart", 9.0);
        p.set("restart", 3.0);
        assertFalse(p.needsRestart());
        assertTrue(p.pendingRestartValues().isEmpty());
    }

    @Test
    public void invalidUpdatesAreRejectedWithParameterName() {
        RuntimeParams p = params();
        IllegalArgumentException high = assertThrows(IllegalArgumentException.class, () -> p.set("live", 1000.0));
        assertTrue(high.getMessage().contains("parameter 'live'"));
        IllegalArgumentException type = assertThrows(IllegalArgumentException.class, () -> p.set("live", "x"));
        assertTrue(type.getMessage().contains("expected a number"));
        assertThrows(IllegalArgumentException.class, () -> p.set("missing", 1.0));
        assertEquals(1.0, p.currentValue("live"));
        assertTrue(p.pendingNextValues().isEmpty());
        assertThrows(IllegalArgumentException.class, () -> p.currentValue("missing"));
    }

    @Test
    public void statusExposesEveryDeclaredParameter() {
        RuntimeParams p = params();
        Map<String, Object> status = p.status();
        assertEquals(3, ((List<?>) status.get("params")).size());
        assertEquals("live", paramStatus(p, "live").get("apply"));
        assertEquals("number", paramStatus(p, "live").get("type"));
        assertEquals("nextNode", paramStatus(p, "next").get("apply"));
        assertEquals("restart", paramStatus(p, "restart").get("apply"));
    }
}
