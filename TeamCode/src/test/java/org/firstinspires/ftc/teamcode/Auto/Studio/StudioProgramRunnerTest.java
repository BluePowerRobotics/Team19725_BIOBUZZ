package org.firstinspires.ftc.teamcode.Auto.Studio;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.Auto.Studio.actions.BuiltinActions;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ProgramParser;
import org.firstinspires.ftc.teamcode.Auto.Studio.params.RuntimeParams;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionArgs;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionDescriptor;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionFactory;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionRegistry;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionServices;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.NodeAction;
import org.firstinspires.ftc.teamcode.Auto.Studio.runtime.ProgramRunner;
import org.firstinspires.ftc.teamcode.Controllers.Sweeper.Sweeper;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.RoadRunner.MecanumDrive;
import org.junit.Test;

/** Scheduling, timeout, cancel, gate and parameter-timing tests for {@link ProgramRunner}. */
public class StudioProgramRunnerTest {

    private static final class RecordingServices implements ActionServices {
        int safeStops;

        @Override
        public MecanumDrive drive() {
            return null;
        }

        @Override
        public Sweeper sweeper() {
            return null;
        }

        @Override
        public Turret turretBig() {
            return null;
        }

        @Override
        public Turret turretSmall() {
            return null;
        }

        @Override
        public void safeStop() {
            safeStops++;
        }
    }

    private static AutoProgram parse(String json) {
        return new ProgramParser(BuiltinActions.registry()).parse(json);
    }

    private static String program(String extra, String entry, String nodes, String edges) {
        return "{\"schema\":\"team19725.auto-program.v1\",\"name\":\"T\"," + extra
                + "\"entry\":\"" + entry + "\",\"nodes\":[" + nodes + "],\"edges\":[" + edges + "]}";
    }

    private static String waitNode(String id, double seconds, String extra) {
        return "{\"id\":\"" + id + "\",\"action\":\"wait\",\"args\":{\"seconds\":" + seconds + "}"
                + (extra == null ? "" : "," + extra) + "}";
    }

    private static String onDone(String from, String to) {
        return "{\"from\":\"" + from + "\",\"to\":\"" + to + "\",\"when\":\"ON_DONE\"}";
    }

    @Test
    public void runsSimpleChainToDoneAndStopsHardware() {
        AutoProgram p = parse(program("", "a",
                waitNode("a", 1.0, null) + "," + waitNode("b", 1.0, null),
                onDone("a", "b")));
        RecordingServices services = new RecordingServices();
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), services);
        runner.load(p, new RuntimeParams(p));
        assertEquals(ProgramRunner.State.IDLE, runner.state());
        runner.start();
        assertEquals(ProgramRunner.State.RUNNING, runner.state());
        assertTrue(services.safeStops >= 1);

        runner.tick(0);
        assertEquals("a", runner.currentNodeId());
        runner.tick(500);
        assertEquals("a", runner.currentNodeId());

        runner.tick(1000);
        assertEquals("b", runner.currentNodeId());
        assertEquals("a", runner.lastNodeId());
        assertEquals("DONE", runner.lastOutcome());

        runner.tick(2000);
        assertEquals(ProgramRunner.State.DONE, runner.state());
        assertNull(runner.currentNodeId());
        assertNull(runner.lastError());
        assertEquals("b", runner.lastNodeId());
        assertTrue(services.safeStops >= 3);
    }

    @Test
    public void timeoutFollowsOnTimeoutEdgeAndRecordsError() {
        AutoProgram p = parse(program("", "a",
                waitNode("a", 5.0, "\"timeoutMs\":100") + ","
                        + waitNode("a2", 0.1, null) + "," + waitNode("b", 0.5, null),
                "{\"from\":\"a\",\"to\":\"a2\",\"when\":\"ON_DONE\"},"
                        + "{\"from\":\"a\",\"to\":\"b\",\"when\":\"ON_TIMEOUT\"}"));
        RecordingServices services = new RecordingServices();
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), services);
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.tick(99);
        assertEquals("a", runner.currentNodeId());
        runner.tick(100);
        assertEquals("b", runner.currentNodeId());
        assertEquals("TIMEOUT", runner.lastOutcome());
        assertEquals("node 'a' timed out after 100 ms", runner.lastError());
        runner.tick(600);
        assertEquals(ProgramRunner.State.DONE, runner.state());
    }

    @Test
    public void timeoutWithoutEdgeIsError() {
        AutoProgram p = parse(program("", "a", waitNode("a", 5.0, "\"timeoutMs\":50"), ""));
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.tick(50);
        assertEquals(ProgramRunner.State.ERROR, runner.state());
        assertEquals("node 'a' timed out after 50 ms", runner.lastError());
    }

    @Test
    public void doneWithoutEdgeCompletesNormally() {
        AutoProgram p = parse(program("", "a", waitNode("a", 0.1, null), ""));
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.tick(100);
        assertEquals(ProgramRunner.State.DONE, runner.state());
        assertNull(runner.lastError());
    }

    @Test
    public void gateEdgeIsPreferredOverOnDoneAndFallsThroughWhenFalse() {
        String gateProgram = program(
                "\"params\":[{\"name\":\"flag\",\"type\":\"boolean\",\"default\":true,\"apply\":\"live\"}],"
                        + "\"paramValues\":{\"flag\":true},",
                "a",
                waitNode("a", 0.1, null) + "," + waitNode("g", 0.1, null) + "," + waitNode("d", 0.1, null),
                "{\"from\":\"a\",\"to\":\"g\",\"when\":\"GATE\",\"expr\":\"flag == true\"},"
                        + onDone("a", "d"));
        AutoProgram p = parse(gateProgram);
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.tick(100);
        assertEquals("g", runner.currentNodeId());
        runner.tick(200);
        assertEquals(ProgramRunner.State.DONE, runner.state());

        AutoProgram p2 = parse(gateProgram);
        ProgramRunner runner2 = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner2.load(p2, new RuntimeParams(p2));
        runner2.setParam("flag", false);
        runner2.start();
        runner2.tick(0);
        runner2.tick(100);
        assertEquals("d", runner2.currentNodeId());
    }

    @Test
    public void gateEvaluationFailureProducesReadableError() {
        String json = program(
                "\"params\":[{\"name\":\"zero\",\"type\":\"number\",\"default\":0,\"apply\":\"live\"}],"
                        + "\"paramValues\":{\"zero\":0},",
                "a",
                waitNode("a", 0.1, null) + "," + waitNode("b", 0.1, null),
                "{\"from\":\"a\",\"to\":\"b\",\"when\":\"GATE\",\"expr\":\"1 / zero == 1\"}");
        AutoProgram p = parse(json);
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.tick(100);
        assertEquals(ProgramRunner.State.ERROR, runner.state());
        assertNotNull(runner.lastError());
        assertTrue(runner.lastError(),
                runner.lastError().startsWith("gate evaluation failed after node 'a':"));
    }

    @Test
    public void stopCancelsActionStopsHardwareAndIgnoresLaterTicks() {
        AutoProgram p = parse(program("", "a", waitNode("a", 10.0, null), ""));
        RecordingServices services = new RecordingServices();
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), services);
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        assertEquals("a", runner.currentNodeId());
        int before = services.safeStops;
        runner.stop();
        assertEquals(ProgramRunner.State.STOPPED, runner.state());
        assertTrue(services.safeStops > before);
        assertNull(runner.currentNodeId());
        runner.tick(100000);
        assertEquals(ProgramRunner.State.STOPPED, runner.state());
    }

    @Test
    public void stopOnIdleKeepsIdle() {
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner.stop();
        assertEquals(ProgramRunner.State.IDLE, runner.state());
    }

    @Test
    public void startWithoutProgramIsRejected() {
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        IllegalStateException e = assertThrows(IllegalStateException.class, runner::start);
        assertEquals("no program loaded", e.getMessage());
        assertThrows(IllegalStateException.class, () -> runner.setParam("x", 1));
        assertThrows(IllegalArgumentException.class, () -> new ProgramRunner(null, null));
    }

    @Test
    public void timelineDelaysNodeEntryUntilStartMs() {
        AutoProgram p = parse(program("", "a",
                waitNode("a", 0.1, null) + "," + waitNode("b", 0.0, "\"startMs\":500"),
                onDone("a", "b")));
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.tick(100);
        assertEquals(ProgramRunner.State.RUNNING, runner.state());
        assertEquals("b", runner.currentNodeId());
        runner.tick(499);
        assertEquals(ProgramRunner.State.RUNNING, runner.state());
        assertEquals("b", runner.currentNodeId());
        runner.tick(500);
        assertEquals(ProgramRunner.State.DONE, runner.state());
    }

    @Test
    public void timelineEndMsLimitsDuration() {
        AutoProgram p = parse(program("", "a",
                waitNode("a", 5.0, "\"startMs\":100,\"endMs\":300") + "," + waitNode("b", 1.0, null),
                "{\"from\":\"a\",\"to\":\"b\",\"when\":\"ON_TIMEOUT\"}"));
        ProgramRunner runner = new ProgramRunner(BuiltinActions.registry(), new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        assertEquals("a", runner.currentNodeId());
        runner.tick(99);
        assertEquals("a", runner.currentNodeId());
        runner.tick(100);
        assertEquals("a", runner.currentNodeId());
        runner.tick(299);
        assertEquals("a", runner.currentNodeId());
        runner.tick(300);
        assertEquals("TIMEOUT", runner.lastOutcome());
        assertEquals("node 'a' timed out after 200 ms", runner.lastError());
        assertEquals("b", runner.currentNodeId());
        runner.tick(1300);
        assertEquals(ProgramRunner.State.DONE, runner.state());
    }

    @Test
    public void factoryExceptionBecomesErrorState() {
        ActionRegistry r = BuiltinActions.registry();
        r.register(new ActionDescriptor("test.boom", "Boom", "Test", "always throws", new ArrayList<ParamSpec>(),
                new ArrayList<String>()), new ActionFactory() {
            @Override
            public NodeAction create(ActionArgs args) {
                throw new IllegalStateException("kaboom");
            }
        });
        AutoProgram p = new ProgramParser(r).parse(program("", "a",
                "{\"id\":\"a\",\"action\":\"test.boom\",\"args\":{}}", ""));
        ProgramRunner runner = new ProgramRunner(r, new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        assertEquals(ProgramRunner.State.ERROR, runner.state());
        assertEquals("node 'a' failed to start: kaboom", runner.lastError());
    }

    @Test
    public void zeroDurationGateCycleHitsTransitionLimit() {
        ActionRegistry r = BuiltinActions.registry();
        r.register(new ActionDescriptor("test.zero", "Zero", "Test", "completes immediately",
                new ArrayList<ParamSpec>(), new ArrayList<String>()), new ActionFactory() {
            @Override
            public NodeAction create(ActionArgs args) {
                return new NodeAction() {
                    @Override
                    public boolean run(long nowMs) {
                        return false;
                    }
                };
            }
        });
        AutoProgram p = new ProgramParser(r).parse(program("", "a",
                "{\"id\":\"a\",\"action\":\"test.zero\",\"args\":{}},"
                        + "{\"id\":\"b\",\"action\":\"test.zero\",\"args\":{}}",
                "{\"from\":\"a\",\"to\":\"b\",\"when\":\"GATE\",\"expr\":\"true\"},"
                        + "{\"from\":\"b\",\"to\":\"a\",\"when\":\"GATE\",\"expr\":\"true\"}"));
        ProgramRunner runner = new ProgramRunner(r, new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        assertEquals(ProgramRunner.State.ERROR, runner.state());
        assertNotNull(runner.lastError());
        assertTrue(runner.lastError().contains("too many node transitions within one tick"));
    }

    @Test
    public void nextNodeParamPromotesAtNextNode() {
        final List<Double> seen = new ArrayList<>();
        ActionRegistry r = new ActionRegistry();
        r.register(new ActionDescriptor("test.rec", "Rec", "Test", "records",
                Arrays.asList(ActionRegistry.num("n", 1.0, -100.0, 100.0, ParamSpec.Apply.NEXT_NODE, "")),
                new ArrayList<String>()), new ActionFactory() {
            @Override
            public NodeAction create(final ActionArgs args) {
                return new NodeAction() {
                    private int runs;

                    @Override
                    public boolean run(long nowMs) {
                        seen.add(args.number("n"));
                        return ++runs < 2;
                    }
                };
            }
        });
        String json = program(
                "\"params\":[{\"name\":\"n\",\"type\":\"number\",\"default\":1,\"min\":0,\"max\":100,"
                        + "\"apply\":\"nextNode\"}],\"paramValues\":{\"n\":1},",
                "a",
                "{\"id\":\"a\",\"action\":\"test.rec\",\"args\":{\"n\":{\"$param\":\"n\"}}},"
                        + "{\"id\":\"b\",\"action\":\"test.rec\",\"args\":{\"n\":{\"$param\":\"n\"}}}",
                onDone("a", "b"));
        AutoProgram p = new ProgramParser(r).parse(json);
        ProgramRunner runner = new ProgramRunner(r, new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.setParam("n", 5.0);
        runner.tick(10);
        runner.tick(20);
        runner.tick(30);
        assertEquals(Arrays.asList(1.0, 1.0, 5.0, 5.0), seen);
        assertEquals(ProgramRunner.State.DONE, runner.state());

        seen.clear();
        runner.setParam("n", 7.0);
        runner.start();
        runner.tick(40);
        assertEquals(7.0, seen.get(0), 0.0);
    }

    @Test
    public void liveParamIsVisibleOnTheNextCycle() {
        final List<Double> seen = new ArrayList<>();
        ActionRegistry r = new ActionRegistry();
        r.register(new ActionDescriptor("test.live", "Live", "Test", "records",
                Arrays.asList(ActionRegistry.num("n", 1.0, -100.0, 100.0, ParamSpec.Apply.LIVE, "")),
                new ArrayList<String>()), new ActionFactory() {
            @Override
            public NodeAction create(final ActionArgs args) {
                return new NodeAction() {
                    private int runs;

                    @Override
                    public boolean run(long nowMs) {
                        seen.add(args.number("n"));
                        return ++runs < 3;
                    }
                };
            }
        });
        String json = program(
                "\"params\":[{\"name\":\"n\",\"type\":\"number\",\"default\":1,\"min\":0,\"max\":100,"
                        + "\"apply\":\"live\"}],\"paramValues\":{\"n\":1},",
                "a", "{\"id\":\"a\",\"action\":\"test.live\",\"args\":{\"n\":{\"$param\":\"n\"}}}", "");
        AutoProgram p = new ProgramParser(r).parse(json);
        ProgramRunner runner = new ProgramRunner(r, new RecordingServices());
        runner.load(p, new RuntimeParams(p));
        runner.start();
        runner.tick(0);
        runner.setParam("n", 9.0);
        runner.tick(10);
        runner.tick(20);
        assertEquals(Arrays.asList(1.0, 9.0, 9.0), seen);
        assertEquals(ProgramRunner.State.DONE, runner.state());
    }
}
