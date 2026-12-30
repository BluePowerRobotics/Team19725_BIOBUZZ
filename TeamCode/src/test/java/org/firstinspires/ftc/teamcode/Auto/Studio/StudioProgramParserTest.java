package org.firstinspires.ftc.teamcode.Auto.Studio;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ArgRef;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.EdgeSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.NodeSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ProgramParser;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionDescriptor;
import org.firstinspires.ftc.teamcode.Auto.Studio.registry.ActionRegistry;
import org.junit.Test;

/** Validation tests for AutoProgram v1 (program → nodes/edges/params/poses/paths). */
public class StudioProgramParserTest {

    private static final String VALID =
            "{"
            + "\"schema\":\"team19725.auto-program.v1\","
            + "\"name\":\"Demo\","
            + "\"teamColor\":\"BLUE\","
            + "\"params\":["
            + "{\"name\":\"speed\",\"type\":\"number\",\"default\":10,\"min\":0,\"max\":100,\"unit\":\"in/s\",\"apply\":\"nextNode\"},"
            + "{\"name\":\"boost\",\"type\":\"boolean\",\"default\":false,\"apply\":\"live\"},"
            + "{\"name\":\"pathSel\",\"type\":\"string\",\"default\":\"p1\",\"apply\":\"nextNode\",\"ref\":\"path\"},"
            + "{\"name\":\"mode\",\"type\":\"enum\",\"default\":\"A\",\"options\":[\"A\",\"B\"],\"apply\":\"restart\"}"
            + "],"
            + "\"paramValues\":{\"speed\":20},"
            + "\"poses\":{\"start\":{\"x\":0,\"y\":0,\"headingDeg\":0}},"
            + "\"paths\":{\"p1\":{\"version\":\"4.0.0\",\"coordinateSystem\":\"roadrunner\","
            + "\"startPoint\":{\"x\":0,\"y\":0,\"headingDeg\":0},\"lines\":[]}},"
            + "\"entry\":\"a\","
            + "\"nodes\":["
            + "{\"id\":\"a\",\"action\":\"demo.wait\",\"args\":{\"seconds\":{\"$param\":\"speed\"}},"
            + "\"timeoutMs\":5000,\"startMs\":100,\"endMs\":900},"
            + "{\"id\":\"b\",\"action\":\"demo.go\",\"args\":{\"x\":{\"$expr\":\"speed + 1\"},"
            + "\"pose\":{\"$pose\":\"start\"},\"which\":{\"$param\":\"pathSel\"}}}"
            + "],"
            + "\"edges\":[{\"from\":\"a\",\"to\":\"b\",\"when\":\"ON_DONE\"},"
            + "{\"from\":\"b\",\"to\":\"a\",\"when\":\"GATE\",\"expr\":\"boost == true\"}]"
            + "}";

    private static ActionRegistry registry() {
        ActionRegistry r = new ActionRegistry();
        r.registerDescriptor(new ActionDescriptor("demo.wait", "Wait", "Test", "wait",
                Arrays.asList(ActionRegistry.num("seconds", 1.0, 0.0, 10.0, ParamSpec.Apply.LIVE, "s")),
                new ArrayList<String>()));
        List<ParamSpec> goParams = new ArrayList<>();
        goParams.add(ActionRegistry.num("x", 0.0, -100.0, 100.0, ParamSpec.Apply.NEXT_NODE, "in"));
        goParams.add(ActionRegistry.string("pose", "", ParamSpec.Apply.NEXT_NODE, ParamSpec.Ref.POSE));
        goParams.add(ActionRegistry.string("which", "", ParamSpec.Apply.NEXT_NODE, ParamSpec.Ref.PATH));
        r.registerDescriptor(new ActionDescriptor("demo.go", "Go", "Test", "go", goParams,
                new ArrayList<String>()));
        return r;
    }

    private static AutoProgram parse(String json) {
        return new ProgramParser(registry()).parse(json);
    }

    private static void expect(String json, String messagePart) {
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class, () -> parse(json));
        assertNotNull(e.getMessage());
        assertTrue("expected message containing [" + messagePart + "] but was: " + e.getMessage(),
                e.getMessage().contains(messagePart));
    }

    @Test
    public void parsesValidProgramWithAllSections() {
        AutoProgram p = parse(VALID);
        assertEquals(AutoProgram.SCHEMA, p.schema);
        assertEquals("Demo", p.name);
        assertEquals("BLUE", p.teamColor);
        assertEquals("a", p.entry);
        assertEquals(2, p.nodes.size());
        assertEquals(2, p.edges.size());
        assertEquals(4, p.params.size());
        assertEquals(1, p.poses.size());
        assertEquals(1, p.paths.size());
        assertEquals(1, p.rawPaths.size());
        assertEquals(20.0, p.paramValues.get("speed"));
        assertTrue(p.warnings.isEmpty());

        ParamSpec speed = p.params.get("speed");
        assertEquals(ParamSpec.Apply.NEXT_NODE, speed.apply);
        assertEquals(10.0, speed.defaultValue);
        assertEquals(0.0, speed.min, 0.0);
        assertEquals(100.0, speed.max, 0.0);
        assertEquals(ParamSpec.Ref.PATH, p.params.get("pathSel").ref);
        assertEquals(ParamSpec.Type.ENUM, p.params.get("mode").type);
    }

    @Test
    public void compilesNodeArgsAndTimelineFields() {
        AutoProgram p = parse(VALID);
        NodeSpec a = p.node("a");
        assertEquals(5000L, a.timeoutMs);
        assertEquals(100L, a.startMs);
        assertEquals(900L, a.endMs);
        assertTrue(a.hasStart());
        assertTrue(a.hasWindow());
        assertEquals(800L, a.effectiveTimeoutMs());
        ArgRef seconds = a.args.get("seconds");
        assertEquals(ArgRef.Kind.PARAM, seconds.kind);
        assertEquals("speed", seconds.name);

        NodeSpec b = p.node("b");
        assertFalse(b.hasStart());
        assertFalse(b.hasWindow());
        assertEquals(ArgRef.Kind.EXPR, b.args.get("x").kind);
        assertEquals(21.0, ((Number) b.args.get("x").expr
                .eval(singleton("speed", 20.0))).doubleValue(), 0.0);
        assertEquals(ArgRef.Kind.POSE, b.args.get("pose").kind);
        assertEquals("start", b.args.get("pose").name);
        assertEquals(ArgRef.Kind.PARAM, b.args.get("which").kind);
    }

    private static java.util.Map<String, Object> singleton(String k, Object v) {
        java.util.Map<String, Object> m = new java.util.LinkedHashMap<>();
        m.put(k, v);
        return m;
    }

    @Test
    public void compilesEdgesAndGateExpression() {
        AutoProgram p = parse(VALID);
        EdgeSpec done = p.edges.get(0);
        assertEquals(EdgeSpec.When.ON_DONE, done.when);
        assertFalse(done.isGate());
        EdgeSpec gate = p.edges.get(1);
        assertTrue(gate.isGate());
        assertEquals("boost == true", gate.gateSource);
        assertEquals(Boolean.TRUE, gate.gate.eval(new java.util.LinkedHashMap<String, Object>() {{
            put("boost", Boolean.TRUE);
        }}));
        assertEquals(1, p.edgesFrom("a").size());
    }

    @Test
    public void rawDocumentAndRawPathsArePreservedIndependently() {
        AutoProgram p = parse(VALID);
        assertEquals(Json.stringifyCompact(Json.parse(VALID)), Json.stringifyCompact(p.raw));
        java.util.Map<String, Object> rawPath = p.rawPaths.get("p1");
        assertEquals("4.0.0", rawPath.get("version"));
        assertEquals("roadrunner", rawPath.get("coordinateSystem"));
        rawPath.put("version", "mutated");
        // p.raw is an independent deep copy of the original document.
        java.util.Map<String, Object> rawPaths = Json.object(p.raw.get("paths"), "paths");
        java.util.Map<String, Object> rawP1 = Json.object(rawPaths.get("p1"), "p1");
        assertEquals("4.0.0", rawP1.get("version"));
        p.raw.put("name", "changed");
        assertEquals("Demo", p.name);
    }

    @Test
    public void rejectsBadDocumentIdentity() {
        expect(VALID.replace("\"schema\":\"team19725.auto-program.v1\",", ""), "missing required field 'schema'");
        expect(VALID.replace("team19725.auto-program.v1", "team19725.auto-program.v2"),
                "unsupported schema 'team19725.auto-program.v2'");
        expect(VALID.replace("\"name\":\"Demo\"", "\"name\":\"\""), "root: 'name' must be a non-empty string");
        expect(VALID.replace("\"teamColor\":\"BLUE\"", "\"teamColor\":\"GREEN\""),
                "teamColor must be 'RED' or 'BLUE'");
        expect(VALID.replace("\"entry\":\"a\",", ""), "missing required field 'entry'");
        expect(VALID.replace("\"entry\":\"a\"", "\"entry\":\"zzz\""), "entry references unknown node 'zzz'");
        String noNodes = VALID.substring(0, VALID.indexOf("\"nodes\":")) + "\"nodes\":[],"
                + VALID.substring(VALID.indexOf("\"edges\":"));
        expect(noNodes, "nodes must be a non-empty array");
        expect(VALID.replace("\"schema\":\"team19725.auto-program.v1\",", "").replace("\"teamColor\"",
                "\"teamColor\""), "missing required field 'schema'");
    }

    @Test
    public void rejectsDuplicateAndBadParameters() {
        expect(VALID.replace("{\"name\":\"mode\"",
                "{\"name\":\"speed\",\"type\":\"number\",\"default\":10,\"apply\":\"live\"},{\"name\":\"mode\""),
                "duplicate parameter 'speed'");
        expect(VALID.replace(",\"options\":[\"A\",\"B\"]", ""), "enum requires options");
        expect(VALID.replace("\"name\":\"pathSel\",\"type\":\"string\"",
                "\"name\":\"pathSel\",\"type\":\"number\"").replace("\"default\":\"p1\"", "\"default\":1"),
                "requires type 'string'");
        expect(VALID.replace("\"paramValues\":{\"speed\":20}",
                "\"paramValues\":{\"speed\":20,\"ghost\":1}"),
                "paramValues references undeclared parameter 'ghost'");
        expect(VALID.replace("\"paramValues\":{\"speed\":20}", "\"paramValues\":{\"speed\":20,\"pathSel\":\"nope\"}"),
                "references unknown path 'nope'");
        expect(VALID.replace("\"default\":\"p1\"", "\"default\":\"missingPath\""),
                "default references unknown path 'missingPath'");
    }

    @Test
    public void rejectsMalformedNodesAndArgs() {
        expect(VALID.replace("\"action\":\"demo.wait\"", "\"action\":\"nope\""), "unknown action 'nope'");
        expect(VALID.replace("\"args\":{\"seconds\":{\"$param\":\"speed\"}},\"timeoutMs\":5000",
                "\"args\":{\"seconds\":{\"$param\":\"speed\"},\"bogus\":1},\"timeoutMs\":5000"),
                "unknown argument 'bogus'");
        expect(VALID.replace("\"$param\":\"speed\"", "\"$param\":\"ghost\""),
                "references undeclared parameter 'ghost'");
        expect(VALID.replace("\"seconds\":{\"$param\":\"speed\"}", "\"seconds\":{\"$param\":\"boost\"}"),
                "has type boolean, expected number");
        expect(VALID.replace("\"x\":{\"$expr\":\"speed + 1\"}", "\"x\":{\"$expr\":\"ghost + 1\"}"),
                "unknown parameter 'ghost'");
        expect(VALID.replace("\"x\":{\"$expr\":\"speed + 1\"}", "\"x\":{\"$expr\":\"boost\"}"),
                "expression has type boolean, expected number");
        expect(VALID.replace("\"pose\":{\"$pose\":\"start\"}", "\"pose\":\"start\""),
                "requires a pose reference");
        expect(VALID.replace("\"$pose\":\"start\"", "\"$pose\":\"nope\""), "unknown pose 'nope'");
        expect(VALID.replace("{\"id\":\"b\"", "{\"id\":\"a\""), "duplicate node id 'a'");
        expect(VALID.replace("\"which\":{\"$param\":\"pathSel\"}", "\"which\":{\"$param\":\"speed\"}"),
                "argument 'which': parameter 'speed' must be a string");
    }

    @Test
    public void rejectsMalformedEdgesAndGates() {
        expect(VALID.replace("\"from\":\"a\"", "\"from\":\"zzz\""), "unknown from node 'zzz'");
        expect(VALID.replace("\"to\":\"b\"", "\"to\":\"zzz\""), "unknown to node 'zzz'");
        expect(VALID.replace("\"when\":\"ON_DONE\"", "\"when\":\"SOON\""), "unknown edge when 'SOON'");
        expect(VALID.replace(",\"when\":\"GATE\",\"expr\":\"boost == true\"", ",\"when\":\"GATE\""),
                "GATE edge requires a non-empty 'expr' string");
        expect(VALID.replace("\"expr\":\"boost == true\"", "\"expr\":\"speed + 1\""),
                "gate expression must be boolean");
        expect(VALID.replace("\"expr\":\"boost == true\"", "\"expr\":\"ghost == true\""),
                "unknown parameter 'ghost'");
        expect(VALID.replace("\"when\":\"ON_DONE\"", "\"when\":\"ON_DONE\",\"expr\":\"true\""),
                "'expr' is only allowed on GATE edges");
        String simple = "{"
                + "\"schema\":\"team19725.auto-program.v1\",\"name\":\"C\",\"entry\":\"a\","
                + "\"nodes\":[{\"id\":\"a\",\"action\":\"demo.wait\"},{\"id\":\"b\",\"action\":\"demo.wait\"}],"
                + "\"edges\":[{\"from\":\"a\",\"to\":\"b\",\"when\":\"ON_DONE\"},"
                + "{\"from\":\"b\",\"to\":\"a\",\"when\":\"ON_DONE\"}]"
                + "}";
        expect(simple, "unconditional cycle without an exit");
    }

    @Test
    public void rejectsBadTimelineAndTimeoutFields() {
        expect(VALID.replace("\"startMs\":100,\"endMs\":900", "\"startMs\":900,\"endMs\":900"),
                "endMs must be greater than startMs");
        expect(VALID.replace("\"startMs\":100", "\"startMs\":-5"),
                "startMs must be a non-negative integer");
        expect(VALID.replace("\"endMs\":900", "\"endMs\":900.5"),
                "endMs must be a non-negative integer");
        expect(VALID.replace("\"startMs\":100", "\"startMs\":\"x\""),
                "startMs must be a number");
        expect(VALID.replace("\"endMs\":900", "\"endMs\":9e18"), "endMs is too large");
        expect(VALID.replace("\"timeoutMs\":5000", "\"timeoutMs\":0"),
                "timeoutMs must be a positive integer");
        expect(VALID.replace("\"timeoutMs\":5000", "\"timeoutMs\":-1"),
                "timeoutMs must be a positive integer");
        expect(VALID.replace("\"timeoutMs\":5000", "\"timeoutMs\":1.5"),
                "timeoutMs must be a positive integer");
        expect(VALID.replace("\"timeoutMs\":5000", "\"timeoutMs\":\"x\""),
                "timeoutMs must be a number");
    }

    @Test
    public void endMsAloneImpliesStartAtZero() {
        String json = VALID
                .replace(",\"timeoutMs\":5000,\"startMs\":100,\"endMs\":900", ",\"endMs\":500");
        AutoProgram p = parse(json);
        NodeSpec a = p.node("a");
        assertEquals(0L, a.startMs);
        assertEquals(500L, a.endMs);
        assertTrue(a.hasStart());
        assertEquals(500L, a.effectiveTimeoutMs());
    }

    @Test
    public void emitsWarningsForUnknownFieldsAndUnreachableNodes() {
        AutoProgram unknownRoot = parse(VALID.replace("\"name\":\"Demo\",", "\"name\":\"Demo\",\"future\":1,"));
        assertTrue(unknownRoot.warnings.stream().anyMatch(w -> w.contains("unknown top-level field 'future'")));
        AutoProgram unknownNode = parse(VALID.replace("\"timeoutMs\":5000,", "\"timeoutMs\":5000,\"tint\":3,"));
        assertTrue(unknownNode.warnings.stream().anyMatch(w -> w.contains("node 'a': unknown field 'tint'")));
        AutoProgram unknownPose = parse(VALID.replace(
                "\"poses\":{\"start\":{\"x\":0,\"y\":0,\"headingDeg\":0}}",
                "\"poses\":{\"start\":{\"x\":0,\"y\":0,\"headingDeg\":0,\"z\":1}}"));
        assertTrue(unknownPose.warnings.stream().anyMatch(w -> w.contains("poses.start: unknown field 'z'")));
        String unreachable = "{"
                + "\"schema\":\"team19725.auto-program.v1\",\"name\":\"U\",\"entry\":\"a\","
                + "\"nodes\":[{\"id\":\"a\",\"action\":\"demo.wait\"},{\"id\":\"c\",\"action\":\"demo.wait\"}],"
                + "\"edges\":[]}";
        AutoProgram u = parse(unreachable);
        assertTrue(u.warnings.stream().anyMatch(w -> w.contains("node 'c' is unreachable from entry")));
    }
}
