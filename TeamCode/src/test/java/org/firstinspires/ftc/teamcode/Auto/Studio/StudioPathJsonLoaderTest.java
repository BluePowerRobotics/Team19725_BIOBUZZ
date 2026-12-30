package org.firstinspires.ftc.teamcode.Auto.Studio;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathException;
import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathJsonLoader;
import org.firstinspires.ftc.teamcode.Auto.Studio.path.PathPlan;
import org.junit.Test;

/**
 * Golden and validation tests for the visualizer .pp.json contract consumed by
 * {@link PathJsonLoader}. Every expected call sequence mirrors the Road Runner
 * Java export of the shipped visualizer bundle.
 */
public class StudioPathJsonLoaderTest {

    private static final double EPS = 1e-9;

    private static PathPlan load(String json) {
        return PathJsonLoader.load(json);
    }

    private static String header(String version, String coord, double x, double y, double h) {
        return "{\"version\":\"" + version + "\""
                + (coord == null ? "" : ",\"coordinateSystem\":\"" + coord + "\"")
                + ",\"startPoint\":{\"x\":" + x + ",\"y\":" + y + ",\"headingDeg\":" + h + "}";
    }

    private static String atomic(String id, String route, String mode, double x, double y, double h) {
        return "{\"kind\":\"atomic\",\"id\":\"" + id + "\",\"route\":\"" + route
                + "\",\"headingMode\":\"" + mode + "\",\"endPoint\":{\"x\":" + x + ",\"y\":" + y
                + ",\"headingDeg\":" + h + "}}";
    }

    private static String readResource(String name) throws Exception {
        InputStream in = StudioPathJsonLoaderTest.class.getResourceAsStream("/auto-studio/paths/" + name);
        assertNotNull("missing fixture " + name, in);
        try {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buf = new byte[4096];
            int n;
            while ((n = in.read(buf)) > 0) {
                out.write(buf, 0, n);
            }
            return new String(out.toByteArray(), StandardCharsets.UTF_8);
        } finally {
            in.close();
        }
    }

    private static void expectError(String json, String part) {
        PathException e = assertThrows(PathException.class, () -> load(json));
        assertNotNull(e.getMessage());
        assertTrue("expected [" + part + "] but was: " + e.getMessage(), e.getMessage().contains(part));
    }

    // ---- coordinate frames -------------------------------------------------

    @Test
    public void v4RoadRunnerFrameIsNotShifted() {
        String json = header("4.0.0", "roadrunner", 3, 4, 30)
                + ",\"lines\":[" + atomic("a", "strafeTo", "constant", 13, 24, 0) + "]}";
        PathPlan plan = load(json);
        assertEquals(3.0, plan.startX, EPS);
        assertEquals(4.0, plan.startY, EPS);
        assertEquals(30.0, plan.startHeadingDeg, EPS);
        assertEquals(Collections.singletonList("strafeToConstantHeading(new Vector2d(13, 24))"),
                plan.callLines());
        PathPlan.Command call = plan.commands.get(0);
        assertEquals(13.0, call.x, EPS);
        assertEquals(24.0, call.y, EPS);
    }

    @Test
    public void v3CanvasFrameIsShiftedByMinus7075Once() {
        String json = header("3.0.0", null, 80.75, 70.75, 90)
                + ",\"lines\":[" + atomic("a", "strafeTo", "constant", 90.75, 60.75, 0) + "]}";
        PathPlan plan = load(json);
        assertEquals(10.0, plan.startX, EPS);
        assertEquals(0.0, plan.startY, EPS);
        assertEquals(90.0, plan.startHeadingDeg, EPS);
        PathPlan.Command call = plan.commands.get(0);
        assertEquals(20.0, call.x, EPS);
        assertEquals(-10.0, call.y, EPS);
        assertEquals(Arrays.asList("strafeToConstantHeading(new Vector2d(20, -10))"), plan.callLines());
    }

    @Test
    public void v4WithExplicitPpCoordinateSystemIsShifted() {
        String json = header("4.0.0", "pp", 70.75, 70.75, 0)
                + ",\"lines\":[" + atomic("a", "strafeTo", "tangent", 80.75, 70.75, 0) + "]}";
        PathPlan plan = load(json);
        assertEquals(0.0, plan.startX, EPS);
        assertEquals(0.0, plan.startY, EPS);
        assertEquals(10.0, plan.commands.get(0).x, EPS);
    }

    @Test
    public void unknownCoordinateSystemIsRejected() {
        expectError(header("4.0.0", "ftc", 0, 0, 0) + ",\"lines\":[]}", "unknown coordinateSystem");
    }

    @Test
    public void v2AndBadVersionsAreRejected() {
        expectError(header("2.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":[]}", "unsupported path document version");
        expectError(header("abc", "roadrunner", 0, 0, 0) + ",\"lines\":[]}", "bad path document version");
    }

    // ---- heading modes -----------------------------------------------------

    @Test
    public void strafeModesMapToBuilderMethodsAndHeadingSemantics() {
        String json = header("4.0.0", "roadrunner", 0, 0, 10) + ",\"lines\":["
                + atomic("t", "strafeTo", "tangent", 10, 10, 0) + ","
                + atomic("c", "strafeTo", "constant", 0, 10, 0) + ","
                + atomic("l", "strafeTo", "linear", -10, 10, 45) + ","
                + atomic("s", "strafeTo", "spline", -10, 0, 90)
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList(
                "strafeTo(new Vector2d(10, 10))",
                "strafeToConstantHeading(new Vector2d(0, 10))",
                "strafeToLinearHeading(new Vector2d(-10, 10), Math.toRadians(45))",
                "strafeToSplineHeading(new Vector2d(-10, 0), Math.toRadians(90))"),
                plan.callLines());
        // tangent and constant keep the incoming heading; linear/spline use end heading.
        assertEquals(10.0, plan.commands.get(0).headingDeg, EPS);
        assertEquals(10.0, plan.commands.get(1).headingDeg, EPS);
        assertEquals(45.0, plan.commands.get(2).headingDeg, EPS);
        assertEquals(90.0, plan.commands.get(3).headingDeg, EPS);
    }

    @Test
    public void splineModesMapToBuilderMethods() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"splineTo\",\"headingMode\":\"tangent\","
                + "\"endPoint\":{\"x\":10,\"y\":10,\"headingDeg\":90}},"
                + "{\"kind\":\"atomic\",\"route\":\"splineTo\",\"headingMode\":\"constant\","
                + "\"endPoint\":{\"x\":10,\"y\":0,\"headingDeg\":90}},"
                + "{\"kind\":\"atomic\",\"route\":\"splineTo\",\"headingMode\":\"linear\","
                + "\"endPoint\":{\"x\":0,\"y\":10,\"headingDeg\":90}},"
                + "{\"kind\":\"atomic\",\"route\":\"splineTo\",\"headingMode\":\"spline\","
                + "\"endPoint\":{\"x\":0,\"y\":0,\"headingDeg\":180}}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList(
                "splineTo(new Vector2d(10, 10), Math.toRadians(90))",
                "splineToConstantHeading(new Vector2d(10, 0), Math.toRadians(90))",
                "splineToLinearHeading(new Pose2d(0, 10, Math.toRadians(90)), Math.toRadians(90))",
                "splineToSplineHeading(new Pose2d(0, 0, Math.toRadians(180)), Math.toRadians(180))"),
                plan.callLines());
    }

    @Test
    public void lineAxisModesMapToBuilderMethods() {
        String json = header("4.0.0", "roadrunner", 0, 0, 45) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"lineToX\",\"headingMode\":\"tangent\","
                + "\"endPoint\":{\"x\":10,\"y\":0,\"headingDeg\":0}},"
                + "{\"kind\":\"atomic\",\"route\":\"lineToX\",\"headingMode\":\"constant\","
                + "\"endPoint\":{\"x\":20,\"y\":0,\"headingDeg\":0}},"
                + "{\"kind\":\"atomic\",\"route\":\"lineToY\",\"headingMode\":\"linear\","
                + "\"endPoint\":{\"x\":0,\"y\":10,\"headingDeg\":90}},"
                + "{\"kind\":\"atomic\",\"route\":\"lineToY\",\"headingMode\":\"spline\","
                + "\"endPoint\":{\"x\":0,\"y\":20,\"headingDeg\":90}}"
                + "]}";
        PathPlan plan = load(json);
        List<PathPlan.Command> calls = plan.commands;
        assertEquals("lineToX", calls.get(0).method);
        assertEquals("lineToXConstantHeading", calls.get(1).method);
        assertEquals("lineToYLinearHeading", calls.get(2).method);
        assertEquals("lineToYSplineHeading", calls.get(3).method);
        assertEquals("lineToX(10)", PathPlan.render(calls.get(0)));
        assertEquals("lineToXConstantHeading(20)", PathPlan.render(calls.get(1)));
        assertEquals("lineToYLinearHeading(10, Math.toRadians(90))", PathPlan.render(calls.get(2)));
        assertEquals("lineToYSplineHeading(20, Math.toRadians(90))", PathPlan.render(calls.get(3)));
    }

    @Test
    public void turnIgnoresEndpointPositionAndKeepsHeading() {
        String json = header("4.0.0", "roadrunner", 5, 6, 10) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"turn\",\"headingMode\":\"linear\","
                + "\"endPoint\":{\"x\":99,\"y\":99,\"headingDeg\":90}}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Collections.singletonList("turnTo(Math.toRadians(90))"), plan.callLines());
        PathPlan.Command call = plan.commands.get(0);
        assertEquals(5.0, call.x, EPS);
        assertEquals(6.0, call.y, EPS);
        assertEquals(90.0, call.headingDeg, EPS);
        assertEquals(90.0, call.endTangentDeg, EPS);
    }

    // ---- tangents / reversed ----------------------------------------------

    @Test
    public void beginTangentWinsOverReversedAndEmitsSetTangent() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"splineTo\",\"headingMode\":\"linear\","
                + "\"reversed\":true,\"beginTangentDeg\":30,\"endTangentDeg\":60,"
                + "\"endPoint\":{\"x\":10,\"y\":0,\"headingDeg\":0}}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList(
                "setTangent(Math.toRadians(30))",
                "splineToLinearHeading(new Pose2d(10, 0, Math.toRadians(0)), Math.toRadians(60))"),
                plan.callLines());
        assertEquals(60.0, plan.commands.get(1).endTangentDeg, EPS);
    }

    @Test
    public void reversedAloneEmitsSetReversed() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"lineToX\",\"headingMode\":\"tangent\","
                + "\"reversed\":true,\"endPoint\":{\"x\":10,\"y\":0,\"headingDeg\":0}}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList("setReversed(true)", "lineToX(10)"), plan.callLines());
        PathPlan.Command call = plan.commands.get(1);
        assertEquals(10.0, call.x, EPS);
        assertEquals(0.0, call.y, EPS);
        assertEquals(0.0, call.headingDeg, EPS);
    }

    @Test
    public void strafeToIgnoresBeginTangentAndReversed() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"strafeTo\",\"headingMode\":\"constant\","
                + "\"reversed\":true,\"beginTangentDeg\":30,"
                + "\"endPoint\":{\"x\":10,\"y\":0,\"headingDeg\":0}}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Collections.singletonList("strafeToConstantHeading(new Vector2d(10, 0))"),
                plan.callLines());
    }

    @Test
    public void splineDefaultsEndTangentToEndpointHeading() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"splineTo\",\"headingMode\":\"tangent\","
                + "\"endPoint\":{\"x\":10,\"y\":10,\"headingDeg\":90}}"
                + "]}";
        PathPlan plan = load(json);
        PathPlan.Command call = plan.commands.get(0);
        assertEquals(90.0, call.endTangentDeg, EPS);
        assertEquals(90.0, call.headingDeg, EPS);
    }

    // ---- lineToX / lineToY axis preservation -------------------------------

    @Test
    public void lineToXPreservesYFromEnteringTangent() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"lineToX\",\"headingMode\":\"tangent\","
                + "\"beginTangentDeg\":45,\"endPoint\":{\"x\":10,\"y\":999,\"headingDeg\":0}}"
                + "]}";
        PathPlan plan = load(json);
        PathPlan.Command call = plan.commands.get(1);
        assertEquals(10.0, call.x, EPS);
        assertEquals(10.0, call.y, 1e-6);
    }

    @Test
    public void lineToYPreservesXFromEnteringTangent() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"lineToY\",\"headingMode\":\"tangent\","
                + "\"beginTangentDeg\":45,\"endPoint\":{\"x\":999,\"y\":10,\"headingDeg\":0}}"
                + "]}";
        PathPlan plan = load(json);
        PathPlan.Command call = plan.commands.get(1);
        assertEquals(10.0, call.x, 1e-6);
        assertEquals(10.0, call.y, EPS);
    }

    @Test
    public void lineToXPerpendicularTangentWarnsAndKeepsY() {
        String json = header("4.0.0", "roadrunner", 0, 0, 90) + ",\"lines\":["
                + atomic("a", "lineToX", "tangent", 10, 999, 90) + "]}";
        PathPlan plan = load(json);
        assertEquals(10.0, plan.commands.get(0).x, EPS);
        assertEquals(0.0, plan.commands.get(0).y, EPS);
        assertEquals(1, plan.warnings.size());
        assertTrue(plan.warnings.get(0).contains("lineToX"));
    }

    @Test
    public void lineToYPerpendicularTangentWarnsAndKeepsX() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + atomic("a", "lineToY", "tangent", 999, 10, 0) + "]}";
        PathPlan plan = load(json);
        assertEquals(0.0, plan.commands.get(0).x, EPS);
        assertEquals(10.0, plan.commands.get(0).y, EPS);
        assertEquals(1, plan.warnings.size());
        assertTrue(plan.warnings.get(0).contains("lineToY"));
    }

    // ---- waits -------------------------------------------------------------

    @Test
    public void legacyWaitFieldsBecomeWaitCommands() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"strafeTo\",\"headingMode\":\"tangent\","
                + "\"waitBeforeMs\":100,\"waitAfterMs\":200,"
                + "\"endPoint\":{\"x\":10,\"y\":0,\"headingDeg\":0}}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList(
                "waitSeconds(0.1)",
                "strafeTo(new Vector2d(10, 0))",
                "waitSeconds(0.2)"), plan.callLines());
    }

    @Test
    public void waitObjectTakesPrecedenceOverLegacyAndZeroIsOmitted() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"strafeTo\",\"headingMode\":\"tangent\","
                + "\"waitBeforeMs\":999,\"waitBefore\":{\"durationMs\":300},"
                + "\"waitAfterMs\":0,"
                + "\"endPoint\":{\"x\":10,\"y\":0,\"headingDeg\":0}}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList(
                "waitSeconds(0.3)",
                "strafeTo(new Vector2d(10, 0))"), plan.callLines());
    }

    @Test
    public void waitBeforeLegacyKeyIsReported() {
        expectError(header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"strafeTo\",\"headingMode\":\"tangent\","
                + "\"waitBeforeMs\":-5,\"endPoint\":{\"x\":1,\"y\":0,\"headingDeg\":0}}]}",
                "waitBeforeMs must be >= 0");
        expectError(header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"strafeTo\",\"headingMode\":\"tangent\","
                + "\"waitAfterMs\":60000,\"endPoint\":{\"x\":1,\"y\":0,\"headingDeg\":0}}]}",
                "unreasonably large");
    }

    // ---- compound / sequence ----------------------------------------------

    @Test
    public void compoundIsFlattenedInOrder() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"compound\",\"id\":\"grp\",\"segments\":["
                + atomic("a", "strafeTo", "tangent", 10, 0, 0) + ","
                + atomic("b", "strafeTo", "tangent", 10, 10, 0) + "]},"
                + atomic("c", "strafeTo", "tangent", 0, 10, 0)
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList(
                "strafeTo(new Vector2d(10, 0))",
                "strafeTo(new Vector2d(10, 10))",
                "strafeTo(new Vector2d(0, 10))"), plan.callLines());
    }

    @Test
    public void sequenceOverridesDefaultLineOrderAndSupportsWaits() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + atomic("a", "strafeTo", "tangent", 10, 0, 0) + ","
                + atomic("b", "strafeTo", "tangent", 0, 10, 0) + "],"
                + "\"sequence\":["
                + "{\"kind\":\"path\",\"lineId\":\"b\"},"
                + "{\"kind\":\"wait\",\"durationMs\":500},"
                + "{\"kind\":\"path\",\"lineId\":\"a\"}"
                + "]}";
        PathPlan plan = load(json);
        assertEquals(Arrays.asList(
                "strafeTo(new Vector2d(0, 10))",
                "waitSeconds(0.5)",
                "strafeTo(new Vector2d(10, 0))"), plan.callLines());
    }

    @Test
    public void sequenceRejectsUnknownLineAndKind() {
        String base = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + atomic("a", "strafeTo", "tangent", 10, 0, 0) + "],";
        expectError(base + "\"sequence\":[{\"kind\":\"path\",\"lineId\":\"nope\"}]}",
                "refers to unknown line 'nope'");
        expectError(base + "\"sequence\":[{\"kind\":\"teleport\"}]}", "unknown sequence kind");
    }

    @Test
    public void emptySequenceFallsBackToLines() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + atomic("a", "strafeTo", "tangent", 10, 0, 0) + "],\"sequence\":[]}";
        PathPlan plan = load(json);
        assertEquals(Collections.singletonList("strafeTo(new Vector2d(10, 0))"), plan.callLines());
    }

    @Test
    public void compoundWithoutSegmentsIsRejected() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0)
                + ",\"lines\":[{\"kind\":\"compound\",\"id\":\"g\"}]}";
        expectError(json, "missing segments[]");
    }

    @Test
    public void unknownLineKindIsRejected() {
        String json = header("4.0.0", "roadrunner", 0, 0, 0)
                + ",\"lines\":[{\"kind\":\"circle\"}]}";
        expectError(json, "unknown line kind 'circle'");
    }

    // ---- field validation --------------------------------------------------

    @Test
    public void unknownRouteAndHeadingModeAreRejected() {
        expectError(header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + atomic("a", "teleport", "tangent", 1, 0, 0) + "]}", "unknown route 'teleport'");
        expectError(header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + atomic("a", "strafeTo", "sideways", 1, 0, 0) + "]}",
                "unknown headingMode 'sideways'");
    }

    @Test
    public void missingFieldsAndBadTypesAreRejected() {
        expectError("{\"version\":\"4.0.0\",\"lines\":[]}", "startPoint must be a JSON object");
        expectError(header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"strafeTo\",\"headingMode\":\"tangent\","
                + "\"endPoint\":{\"x\":1,\"headingDeg\":0}}]}", "endPoint.y");
        expectError(header("4.0.0", "roadrunner", 0, 0, 0) + ",\"lines\":["
                + "{\"kind\":\"atomic\",\"route\":\"strafeTo\",\"headingMode\":\"tangent\","
                + "\"reversed\":\"yes\",\"endPoint\":{\"x\":1,\"y\":0,\"headingDeg\":0}}]}",
                "reversed must be a boolean");
        expectError("{ not json", "invalid JSON");
    }

    // ---- real visualizer export fixtures (golden) -------------------------

    @Test
    public void goldenStraightFixture() throws Exception {
        PathPlan plan = load(readResource("golden-straight-v4.pp.json"));
        assertEquals(0.0, plan.startX, EPS);
        assertEquals(0.0, plan.startY, EPS);
        assertEquals(0.0, plan.startHeadingDeg, EPS);
        assertEquals(Arrays.asList(
                "waitSeconds(0.5)",
                "strafeToConstantHeading(new Vector2d(20, 0))",
                "waitSeconds(0.25)"), plan.callLines());
        assertTrue(plan.warnings.isEmpty());
    }

    @Test
    public void goldenCurveFixture() throws Exception {
        PathPlan plan = load(readResource("golden-curve-v4.pp.json"));
        assertEquals(0.0, plan.startX, EPS);
        assertEquals(0.0, plan.startY, EPS);
        assertEquals(Arrays.asList(
                "setTangent(Math.toRadians(0))",
                "splineToLinearHeading(new Pose2d(10, 10, Math.toRadians(90)), Math.toRadians(45))",
                "strafeToLinearHeading(new Vector2d(20, 0), Math.toRadians(90))",
                "turnTo(Math.toRadians(90))"), plan.callLines());
        assertEquals(10.0, plan.commands.get(1).x, EPS);
        assertEquals(10.0, plan.commands.get(1).y, EPS);
        assertEquals(45.0, plan.commands.get(1).endTangentDeg, EPS);
        assertEquals(20.0, plan.commands.get(2).x, EPS);
    }

    @Test
    public void goldenAxisV3Fixture() throws Exception {
        PathPlan plan = load(readResource("golden-axis-v3.pp.json"));
        assertEquals(0.0, plan.startX, EPS);
        assertEquals(0.0, plan.startY, EPS);
        assertEquals(0.0, plan.startHeadingDeg, EPS);
        assertEquals(Arrays.asList(
                "lineToX(20)",
                "lineToYLinearHeading(20, Math.toRadians(45))"), plan.callLines());
        assertEquals(20.0, plan.commands.get(0).x, EPS);
        assertEquals(0.0, plan.commands.get(0).y, EPS);
        assertEquals(20.0, plan.commands.get(1).x, EPS);
        assertEquals(20.0, plan.commands.get(1).y, EPS);
        assertEquals(1, plan.warnings.size());
        assertTrue(plan.warnings.get(0).contains("lineToY"));
    }

    // ---- real team exports from the shipped visualizer (v3.0.0) -------------

    @Test
    public void realHiveDownExportLoads() throws Exception {
        PathPlan plan = load(readResource("real-hivedown-v3.pp.json"));
        assertEquals(-8.75, plan.startX, EPS);
        assertEquals(61.43031496, plan.startY, EPS);
        assertEquals(90.0, plan.startHeadingDeg, EPS);
        assertEquals(1, plan.commands.size());
        PathPlan.Command c = plan.commands.get(0);
        assertEquals(PathPlan.Kind.CALL, c.kind);
        assertEquals("strafeTo", c.method);
        assertEquals(-9.05, c.x, EPS);
        assertEquals(-57.85, c.y, EPS);
        assertTrue(plan.warnings.isEmpty());
    }

    @Test
    public void realPushGroundBallExportKeepsSegmentsTangentsAndWaits() throws Exception {
        PathPlan plan = load(readResource("real-pushgroundball-v3.pp.json"));
        assertEquals(-11.75, plan.startX, EPS);
        assertEquals(-61.93031496, plan.startY, EPS);
        assertEquals(90.0, plan.startHeadingDeg, EPS);
        List<PathPlan.Command> cs = plan.commands;
        assertEquals(13, cs.size());
        assertEquals(Arrays.asList(
                PathPlan.Kind.CALL, PathPlan.Kind.CALL, PathPlan.Kind.SET_REVERSED,
                PathPlan.Kind.CALL, PathPlan.Kind.WAIT, PathPlan.Kind.CALL, PathPlan.Kind.WAIT,
                PathPlan.Kind.CALL, PathPlan.Kind.WAIT, PathPlan.Kind.CALL, PathPlan.Kind.WAIT,
                PathPlan.Kind.SET_REVERSED, PathPlan.Kind.CALL), kinds(cs));
        String[] methods = {"splineToSplineHeading", "splineTo", "splineToSplineHeading",
                "strafeToLinearHeading", "strafeToConstantHeading", "strafeToLinearHeading",
                "splineToSplineHeading"};
        double[] xs = {-9.05, -57.64, -57.64, -34.05, -24.75, -10.93, -61.91};
        double[] ys = {-47.25, -56.85, -22.75, 51.35, 56.85, 46.25, 25.25};
        int ci = 0;
        for (PathPlan.Command c : cs) {
            if (c.kind == PathPlan.Kind.CALL) {
                assertEquals(methods[ci], c.method);
                assertEquals(xs[ci], c.x, EPS);
                assertEquals(ys[ci], c.y, EPS);
                ci++;
            }
        }
        assertEquals(7, ci);
        assertEquals(2.5, cs.get(4).value, EPS);
        assertEquals(3.0, cs.get(6).value, EPS);
        assertEquals(2.5, cs.get(8).value, EPS);
        assertEquals(3.0, cs.get(10).value, EPS);
        assertTrue(plan.warnings.isEmpty());
    }

    @Test
    public void realParkAfterHiveDownExportLoads() throws Exception {
        PathPlan plan = load(readResource("real-parkafterhivedown-v3.pp.json"));
        assertEquals(-10.75, plan.startX, EPS);
        assertEquals(-57.85, plan.startY, EPS);
        assertEquals(90.0, plan.startHeadingDeg, EPS);
        assertEquals(Arrays.asList("splineTo", "splineToSplineHeading"), methods(plan.commands));
        assertEquals(-47.95, plan.commands.get(0).x, EPS);
        assertEquals(-30.05, plan.commands.get(0).y, EPS);
        assertEquals(-61.91, plan.commands.get(1).x, EPS);
        assertEquals(25.25, plan.commands.get(1).y, EPS);
        assertEquals(110.0, plan.commands.get(1).endTangentDeg, EPS);
    }

    private static List<PathPlan.Kind> kinds(List<PathPlan.Command> cs) {
        List<PathPlan.Kind> out = new java.util.ArrayList<>();
        for (PathPlan.Command c : cs) {
            out.add(c.kind);
        }
        return out;
    }

    private static List<String> methods(List<PathPlan.Command> cs) {
        List<String> out = new java.util.ArrayList<>();
        for (PathPlan.Command c : cs) {
            if (c.kind == PathPlan.Kind.CALL) {
                out.add(c.method);
            }
        }
        return out;
    }
}
