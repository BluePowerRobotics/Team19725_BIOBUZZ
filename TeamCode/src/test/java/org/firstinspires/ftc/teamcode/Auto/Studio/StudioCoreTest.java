package org.firstinspires.ftc.teamcode.Auto.Studio;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.assertThrows;

import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.Expr;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;
import org.junit.Test;

/**
 * JVM tests for the dependency-free JSON layer, the expression subset and the
 * shared parameter declaration model.
 */
public class StudioCoreTest {

    // ---------------------------------------------------------------- Json

    @Test
    public void jsonRoundTripsNestedValues() {
        String text = "{\"name\":\"demo\",\"n\":3,\"pi\":3.5,\"ok\":true,\"nil\":null,\"list\":[1,\"x\",false],\"obj\":{\"a\":1}}";
        Object parsed = Json.parse(text);
        String compact = Json.stringifyCompact(parsed);
        assertEquals(compact, Json.stringifyCompact(Json.parse(compact)));
        Map<String, Object> root = Json.object(parsed, "root");
        assertEquals("demo", root.get("name"));
        assertEquals(3.0, ((Number) root.get("n")).doubleValue(), 0.0);
        assertEquals(Boolean.TRUE, root.get("ok"));
        assertEquals(3, Json.array(root.get("list"), "list").size());
    }

    @Test
    public void jsonWriterEscapesStrings() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("s", "line1\nline2\t\"q\"\\u\\");
        String compact = Json.stringifyCompact(m);
        assertEquals("line1\nline2\t\"q\"\\u\\", Json.object(Json.parse(compact), "root").get("s"));
    }

    @Test
    public void jsonRejectsMalformedInput() {
        assertTrue(assertThrows(Json.JsonException.class, () -> Json.parse("{")).getMessage().contains("Unexpected end"));
        assertTrue(assertThrows(Json.JsonException.class, () -> Json.parse("{\"a\":1,\"a\":2}")).getMessage()
                .contains("Duplicate object key"));
        assertTrue(assertThrows(Json.JsonException.class, () -> Json.parse("{\"a\":1} tail")).getMessage()
                .contains("trailing"));
        assertTrue(assertThrows(Json.JsonException.class, () -> Json.parse("\"bad\\q\"")).getMessage()
                .contains("Bad escape"));
        assertTrue(assertThrows(Json.JsonException.class, () -> Json.parse("{\"a\":01}")).getMessage()
                .contains("Expected ',' or '}'"));
        assertThrows(Json.JsonException.class, () -> Json.parse("[1,]"));
        assertThrows(Json.JsonException.class, () -> Json.parse("NaN"));
        assertThrows(Json.JsonException.class, () -> Json.object(Json.parse("[]"), "x"));
        assertThrows(Json.JsonException.class, () -> Json.array(Json.parse("{}"), "x"));
    }

    @Test
    public void jsonWriterRejectsNonFiniteNumbers() {
        assertThrows(Json.JsonException.class, () -> Json.stringifyCompact(Double.NaN));
        assertThrows(Json.JsonException.class, () -> Json.stringifyCompact(Double.POSITIVE_INFINITY));
        assertThrows(Json.JsonException.class, () -> Json.stringifyCompact(new Object()));
    }

    // ---------------------------------------------------------------- Expr

    private static double num(String src, Map<String, Object> vars) {
        Expr e = Expr.parse(src);
        Object v = e.eval(vars);
        assertTrue("expected number for " + src + " but got " + v, v instanceof Number);
        return ((Number) v).doubleValue();
    }

    @Test
    public void exprArithmeticPrecedenceAndParentheses() {
        Map<String, Object> noVars = new LinkedHashMap<>();
        assertEquals(7.0, num("1 + 2 * 3", noVars), 1e-12);
        assertEquals(9.0, num("(1 + 2) * 3", noVars), 1e-12);
        assertEquals(-2.5, num("10 / 4 - 5", noVars), 1e-12);
        assertEquals(2.0, num("-(1 - 3)", noVars), 1e-12);
    }

    @Test
    public void exprReadsVariables() {
        Map<String, Object> vars = new LinkedHashMap<>();
        vars.put("speed", 20.0);
        vars.put("offset", 5.0);
        vars.put("flag", Boolean.TRUE);
        vars.put("mode", "A");
        assertEquals(45.0, num("speed * 2 + offset", vars), 1e-12);
        assertEquals("AB", Expr.parse("\"A\" + \"B\"").eval(vars));
        assertEquals(Boolean.TRUE, Expr.parse("mode == \"A\"").eval(vars));
        assertEquals(Boolean.FALSE, Expr.parse("mode != \"A\"").eval(vars));
        assertEquals(Boolean.TRUE, Expr.parse("speed > 1 && flag && !(offset < 0)").eval(vars));
        assertEquals(Boolean.FALSE, Expr.parse("flag && speed < 1 || false").eval(vars));
        assertEquals(Boolean.TRUE, Expr.parse("flag || speed < 1").eval(vars));
    }

    @Test
    public void exprTypeChecking() {
        Map<String, Expr.ValueType> types = new LinkedHashMap<>();
        types.put("speed", Expr.ValueType.NUMBER);
        types.put("flag", Expr.ValueType.BOOLEAN);
        types.put("mode", Expr.ValueType.STRING);
        java.util.function.Function<String, Expr.ValueType> lookup = types::get;
        assertEquals(Expr.ValueType.NUMBER, Expr.parse("speed * 2").type(lookup));
        assertEquals(Expr.ValueType.BOOLEAN, Expr.parse("speed > 1 && flag").type(lookup));
        assertEquals(Expr.ValueType.BOOLEAN, Expr.parse("mode == \"A\"").type(lookup));
        assertEquals(Expr.ValueType.STRING, Expr.parse("mode + \"x\"").type(lookup));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("speed && flag").type(lookup));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("mode > 1").type(lookup));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("!speed").type(lookup));
    }

    @Test
    public void exprCollectsVariableNames() {
        assertEquals(new java.util.HashSet<>(Arrays.asList("a", "b")), Expr.parse("a + b * a").variables());
    }

    @Test
    public void exprRejectsMalformedExpressions() {
        assertThrows(IllegalArgumentException.class, () -> Expr.parse(""));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("1 +"));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("(1 + 2"));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("1 @ 2"));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("\"unterminated"));
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("a + b").eval(new LinkedHashMap<String, Object>()));
        Map<String, Object> vars = new LinkedHashMap<>();
        vars.put("a", 1.0);
        assertThrows(IllegalArgumentException.class, () -> Expr.parse("a / 0").eval(vars));
    }

    // ---------------------------------------------------------------- ParamSpec

    @Test
    public void paramSpecNormalizesEachType() {
        ParamSpec number = new ParamSpec("n", ParamSpec.Type.NUMBER, 0.0, 0.0, 10.0, null, null, null,
                ParamSpec.Apply.LIVE, null, ParamSpec.Ref.NONE);
        assertEquals(3.5, number.normalize(3.5));
        assertEquals(3.0, number.normalize(3));
        assertThrows(IllegalArgumentException.class, () -> number.normalize(11.0));
        assertThrows(IllegalArgumentException.class, () -> number.normalize(-1.0));
        assertThrows(IllegalArgumentException.class, () -> number.normalize("3"));

        ParamSpec integer = new ParamSpec("i", ParamSpec.Type.INTEGER, 0L, null, null, null, null, null,
                ParamSpec.Apply.NEXT_NODE, null, ParamSpec.Ref.NONE);
        assertEquals(3L, integer.normalize(3.0));
        assertThrows(IllegalArgumentException.class, () -> integer.normalize(3.5));

        ParamSpec bool = ParamSpec.of("b", ParamSpec.Type.BOOLEAN, false, ParamSpec.Apply.LIVE);
        assertEquals(Boolean.TRUE, bool.normalize(true));
        assertThrows(IllegalArgumentException.class, () -> bool.normalize("true"));

        ParamSpec str = ParamSpec.of("s", ParamSpec.Type.STRING, "", ParamSpec.Apply.LIVE);
        assertEquals("x", str.normalize("x"));
        assertThrows(IllegalArgumentException.class, () -> str.normalize(1));

        ParamSpec en = new ParamSpec("e", ParamSpec.Type.ENUM, "A", null, null, null, null,
                Arrays.asList("A", "B"), ParamSpec.Apply.RESTART, null, ParamSpec.Ref.NONE);
        assertEquals("B", en.normalize("B"));
        assertThrows(IllegalArgumentException.class, () -> en.normalize("C"));

        assertThrows(IllegalArgumentException.class, () -> number.normalize(null));
    }

    @Test
    public void paramSpecParsesDeclaration() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("name", "speed");
        m.put("type", "number");
        m.put("default", 10);
        m.put("min", 0);
        m.put("max", 100);
        m.put("unit", "in/s");
        m.put("apply", "nextNode");
        m.put("description", "desc");
        ParamSpec spec = ParamSpec.parse(m, true);
        assertEquals("speed", spec.name);
        assertEquals(ParamSpec.Type.NUMBER, spec.type);
        assertEquals(10.0, spec.defaultValue);
        assertEquals(ParamSpec.Apply.NEXT_NODE, spec.apply);
        assertEquals("in/s", spec.unit);
        Map<String, Object> json = spec.toJsonMap(true);
        assertEquals("speed", json.get("name"));
        assertEquals("number", json.get("type"));
        assertEquals("nextNode", json.get("apply"));
        assertEquals(10.0, json.get("default"));

        Map<String, Object> missingDefault = new LinkedHashMap<>(m);
        missingDefault.remove("default");
        assertThrows(IllegalArgumentException.class, () -> ParamSpec.parse(missingDefault, true));
        Map<String, Object> badRange = new LinkedHashMap<>(m);
        badRange.put("min", 200);
        assertThrows(IllegalArgumentException.class, () -> ParamSpec.parse(badRange, true));
        Map<String, Object> ref = new LinkedHashMap<>(m);
        ref.put("ref", "path");
        assertEquals(ParamSpec.Ref.PATH, ParamSpec.parse(ref, true).ref);
        // allowRef=false tolerates and ignores the ref field (stays NONE).
        assertEquals(ParamSpec.Ref.NONE, ParamSpec.parse(ref, false).ref);
    }
}
