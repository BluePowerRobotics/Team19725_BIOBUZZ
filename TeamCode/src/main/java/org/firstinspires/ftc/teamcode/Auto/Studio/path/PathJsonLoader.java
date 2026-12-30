package org.firstinspires.ftc.teamcode.Auto.Studio.path;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.Json;

/**
 * Consumes Road Runner visualizer {@code .pp.json} documents (v3/v4) and
 * produces the exact builder call sequence of the visualizer's Java export.
 *
 * <p>Reference semantics (taken from the shipped visualizer v4.0.0 bundle):
 * <ul>
 *   <li>steps are the flattened leaf lines in {@code lines} order, or the
 *       {@code sequence} entries when non-empty (entries: {@code {kind:"path",
 *       lineId}} or {@code {kind:"wait", durationMs}});</li>
 *   <li>for every leaf: waitBefore, then {@code setTangent}/{@code setReversed}
 *       for every route except {@code strafeTo} ({@code beginTangentDeg} wins
 *       over {@code reversed}), then the route call, then waitAfter;</li>
 *   <li>{@code lineToX}/{@code lineToY} keep the other axis as predicted by
 *       the visualizer: {@code y' = y + (x'-x)*tan(t)} / {@code x' = x +
 *       (y'-y)/tan(t)}; {@code turn} keeps the position; {@code splineTo}
 *       defaults its end tangent to the endpoint heading;</li>
 *   <li>v3 canvas coordinates (0..141.5) are shifted by -70.75 once; v4 /
 *       {@code coordinateSystem:"roadrunner"} documents are already in the RR
 *       frame.</li>
 * </ul>
 */
public final class PathJsonLoader {
    public static final String UNSET_FIELD = "??";

    private PathJsonLoader() {
    }

    public static PathPlan load(String json) {
        Object parsed;
        try {
            parsed = Json.parse(json);
        } catch (Json.JsonException e) {
            throw new PathException("invalid JSON: " + e.getMessage());
        }
        return load(parsed);
    }

    public static PathPlan load(Object parsed) {
        Map<String, Object> root = object(parsed, "path document");
        String version = string(root.get("version"), "version");
        int major = majorVersion(version);
        if (major != 3 && major != 4) {
            throw new PathException("unsupported path document version '" + version
                    + "': please re-export as v3 or v4 from the Road Runner visualizer");
        }
        boolean rrFrame;
        Object coord = root.get("coordinateSystem");
        if (coord != null) {
            String c = string(coord, "coordinateSystem");
            if ("roadrunner".equals(c)) {
                rrFrame = true;
            } else if ("pp".equals(c)) {
                rrFrame = false;
            } else {
                throw new PathException("unknown coordinateSystem '" + c + "'");
            }
        } else {
            rrFrame = major >= 4;
        }
        double shift = rrFrame ? 0.0 : -70.75;

        Map<String, Object> start = object(root.get("startPoint"), "startPoint");
        double startX = finite(start.get("x"), "startPoint.x");
        double startY = finite(start.get("y"), "startPoint.y");
        double startHeading = finite(start.get("headingDeg"), "startPoint.headingDeg");

        List<Object> linesRaw = array(root.get("lines"), "lines");
        List<Object> flat = new ArrayList<>();
        Map<String, Object> byId = new LinkedHashMap<>();
        for (Object o : linesRaw) {
            flattenLine(o, flat, byId);
        }

        List<Object> order;
        Object seq = root.get("sequence");
        if (seq != null && seq instanceof List && !((List<?>) seq).isEmpty()) {
            order = new ArrayList<>();
            List<?> sequence = (List<?>) seq;
            for (int i = 0; i < sequence.size(); i++) {
                Map<String, Object> item = object(sequence.get(i), "sequence[" + i + "]");
                String kind = string(item.get("kind"), "sequence[" + i + "].kind");
                if ("wait".equals(kind)) {
                    double ms = finite(item.get("durationMs"), "sequence[" + i + "].durationMs");
                    if (ms < 0) {
                        throw new PathException("sequence[" + i + "].durationMs must be >= 0");
                    }
                    order.add(item);
                } else if ("path".equals(kind)) {
                    String lineId = string(item.get("lineId"), "sequence[" + i + "].lineId");
                    Object line = byId.get(lineId);
                    if (line == null) {
                        throw new PathException("sequence[" + i + "].lineId refers to unknown line '" + lineId + "'");
                    }
                    List<Object> expanded = new ArrayList<>();
                    flattenLine(line, expanded, new LinkedHashMap<String, Object>());
                    order.addAll(expanded);
                } else {
                    throw new PathException("sequence[" + i + "]: unknown sequence kind '" + kind + "'");
                }
            }
        } else {
            order = flat;
        }

        List<PathPlan.Command> commands = new ArrayList<>();
        List<String> warnings = new ArrayList<>();
        double px = startX;
        double py = startY;
        double pheading = startHeading;
        double prevEndTangent = startHeading;
        for (Object o : order) {
            Map<String, Object> line = object(o, "line");
            if (line.containsKey("kind") && "wait".equals(line.get("kind"))) {
                double ms = finite(line.get("durationMs"), "sequence wait durationMs");
                if (ms < 0) {
                    throw new PathException("sequence wait durationMs must be >= 0");
                }
                if (ms > 0) {
                    commands.add(PathPlan.Command.wait(ms / 1000.0));
                }
                continue;
            }
            String route = string(line.get("route"), "line route");
            String mode = string(line.get("headingMode"), "line headingMode");
            if (!SUPPORTED_ROUTES.contains(route)) {
                throw new PathException("unknown route '" + route + "' (supported: strafeTo, splineTo, lineToX, lineToY, turn)");
            }
            if (!SUPPORTED_HEADING_MODES.contains(mode)) {
                throw new PathException("unknown headingMode '" + mode + "' (supported: tangent, constant, linear, spline)");
            }
            Map<String, Object> endPoint = object(line.get("endPoint"), "line endPoint");
            double ax = finite(endPoint.get("x"), "line endPoint.x");
            double ay = finite(endPoint.get("y"), "line endPoint.y");
            double aheading = finite(endPoint.get("headingDeg"), "line endPoint.headingDeg");
            Double beginTangent = optionalFinite(line.get("beginTangentDeg"), "beginTangentDeg");
            Double endTangent = optionalFinite(line.get("endTangentDeg"), "endTangentDeg");
            boolean reversed = false;
            if (line.containsKey("reversed")) {
                Object r = line.get("reversed");
                if (!(r instanceof Boolean)) {
                    throw new PathException("line reversed must be a boolean");
                }
                reversed = (Boolean) r;
            }
            double waitBefore = waitMs(line, "before");
            double waitAfter = waitMs(line, "after");

            // Op(): incoming tangent and effective end pose in the visualizer frame.
            double s = prevEndTangent;
            if (reversed) {
                s = pheading + 180.0;
            }
            if (beginTangent != null) {
                s = beginTangent;
            }
            double endX = ax;
            double endY = ay;
            double l = s;
            double endHeading = aheading;
            if ("strafeTo".equals(route)) {
                double dx = ax - px;
                double dy = ay - py;
                double dir = Math.hypot(dx, dy) > 1e-9 ? Math.toDegrees(Math.atan2(dy, dx)) : s;
                s = dir;
                l = dir;
                endHeading = dir + (pheading - s);
            } else if ("splineTo".equals(route)) {
                l = endTangent != null ? endTangent : aheading;
                endHeading = aheading;
            } else if ("lineToX".equals(route)) {
                double cos = Math.cos(Math.toRadians(s));
                double sin = Math.sin(Math.toRadians(s));
                if (Math.abs(cos) <= 1e-9) {
                    warnings.add("lineToX: the entering tangent is perpendicular to the x-axis; use lineToY instead.");
                    endY = py;
                } else {
                    endY = py + (ax - px) * sin / cos;
                }
                endX = ax;
                l = s;
                endHeading = s + (pheading - s);
            } else if ("lineToY".equals(route)) {
                double cos = Math.cos(Math.toRadians(s));
                double sin = Math.sin(Math.toRadians(s));
                if (Math.abs(sin) <= 1e-9) {
                    warnings.add("lineToY: the entering tangent is perpendicular to the y-axis; use lineToX instead.");
                    endX = px;
                } else {
                    endX = px + (ay - py) * cos / sin;
                }
                endY = ay;
                l = s;
                endHeading = s + (pheading - s);
            } else if ("turn".equals(route)) {
                endX = px;
                endY = py;
                l = s + (aheading - pheading);
                endHeading = aheading;
            }
            switch (mode) {
                case "constant":
                    endHeading = pheading;
                    break;
                case "linear":
                case "spline":
                    endHeading = aheading;
                    break;
                default: // tangent
                    endHeading = l + (pheading - s);
                    break;
            }

            if (waitBefore > 0) {
                commands.add(PathPlan.Command.wait(waitBefore / 1000.0));
            }
            if (!"strafeTo".equals(route)) {
                if (beginTangent != null) {
                    commands.add(PathPlan.Command.setTangent(beginTangent));
                } else if (reversed) {
                    commands.add(PathPlan.Command.setReversed());
                }
            }
            String method = methodFor(route, mode);
            commands.add(PathPlan.Command.call(route, mode, method, endX + shift, endY + shift,
                    endHeading, l));
            if (waitAfter > 0) {
                commands.add(PathPlan.Command.wait(waitAfter / 1000.0));
            }
            px = endX;
            py = endY;
            pheading = endHeading;
            prevEndTangent = l;
        }
        return new PathPlan(startX + shift, startY + shift, startHeading, commands, warnings);
    }

    private static final java.util.Set<String> SUPPORTED_ROUTES =
            new java.util.HashSet<>(java.util.Arrays.asList("strafeTo", "splineTo", "lineToX", "lineToY", "turn"));
    private static final java.util.Set<String> SUPPORTED_HEADING_MODES =
            new java.util.HashSet<>(java.util.Arrays.asList("tangent", "constant", "linear", "spline"));

    private static String methodFor(String route, String mode) {
        switch (route) {
            case "turn":
                return "turnTo";
            case "strafeTo":
                switch (mode) {
                    case "constant":
                        return "strafeToConstantHeading";
                    case "linear":
                        return "strafeToLinearHeading";
                    case "spline":
                        return "strafeToSplineHeading";
                    default:
                        return "strafeTo";
                }
            case "splineTo":
                switch (mode) {
                    case "constant":
                        return "splineToConstantHeading";
                    case "linear":
                        return "splineToLinearHeading";
                    case "spline":
                        return "splineToSplineHeading";
                    default:
                        return "splineTo";
                }
            case "lineToX":
                switch (mode) {
                    case "constant":
                        return "lineToXConstantHeading";
                    case "linear":
                        return "lineToXLinearHeading";
                    case "spline":
                        return "lineToXSplineHeading";
                    default:
                        return "lineToX";
                }
            case "lineToY":
                switch (mode) {
                    case "constant":
                        return "lineToYConstantHeading";
                    case "linear":
                        return "lineToYLinearHeading";
                    case "spline":
                        return "lineToYSplineHeading";
                    default:
                        return "lineToY";
                }
            default:
                throw new PathException("unknown route '" + route + "'");
        }
    }

    private static void flattenLine(Object raw, List<Object> out, Map<String, Object> byId) {
        Map<String, Object> line = object(raw, "line");
        Object kindObj = line.get("kind");
        String kind = kindObj == null ? "atomic" : string(kindObj, "line kind");
        if ("compound".equals(kind)) {
            Object id = line.get("id");
            if (id instanceof String) {
                byId.put((String) id, line);
            }
            Object segs = line.get("segments");
            if (!(segs instanceof List)) {
                throw new PathException("compound line '" + id + "' is missing segments[]");
            }
            for (Object seg : (List<?>) segs) {
                flattenLine(seg, out, byId);
            }
            return;
        }
        if (!"atomic".equals(kind)) {
            throw new PathException("unknown line kind '" + kind + "'");
        }
        Object id = line.get("id");
        if (id instanceof String) {
            byId.put((String) id, line);
        }
        out.add(line);
    }

    private static double waitMs(Map<String, Object> line, String which) {
        String legacyKey = "before".equals(which) ? "waitBeforeMs" : "waitAfterMs";
        String objKey = "before".equals(which) ? "waitBefore" : "waitAfter";
        Double objMs = null;
        Object o = line.get(objKey);
        if (o != null) {
            Map<String, Object> w = object(o, objKey);
            if (w.get("durationMs") != null) {
                objMs = finite(w.get("durationMs"), objKey + ".durationMs");
            }
        }
        Double legacyMs = null;
        if (line.get(legacyKey) != null) {
            legacyMs = finite(line.get(legacyKey), legacyKey);
        }
        double ms = objMs != null ? objMs : (legacyMs != null ? legacyMs : 0.0);
        if (ms < 0) {
            throw new PathException(legacyKey + " must be >= 0");
        }
        if (ms >= 60000) {
            throw new PathException(legacyKey + " is unreasonably large (" + ms + " ms)");
        }
        return ms;
    }

    private static int majorVersion(String version) {
        int dot = version.indexOf('.');
        String major = dot >= 0 ? version.substring(0, dot) : version;
        try {
            return Integer.parseInt(major);
        } catch (NumberFormatException e) {
            throw new PathException("bad path document version '" + version + "'");
        }
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> object(Object v, String what) {
        if (!(v instanceof Map)) {
            throw new PathException(what + " must be a JSON object");
        }
        return (Map<String, Object>) v;
    }

    @SuppressWarnings("unchecked")
    private static List<Object> array(Object v, String what) {
        if (!(v instanceof List)) {
            throw new PathException(what + " must be a JSON array");
        }
        return (List<Object>) v;
    }

    private static String string(Object v, String what) {
        if (!(v instanceof String) || ((String) v).isEmpty()) {
            throw new PathException(what + " must be a non-empty string");
        }
        return (String) v;
    }

    private static double finite(Object v, String what) {
        if (!(v instanceof Number)) {
            throw new PathException(what + " must be a finite number");
        }
        double d = ((Number) v).doubleValue();
        if (Double.isNaN(d) || Double.isInfinite(d)) {
            throw new PathException(what + " must be a finite number");
        }
        return d;
    }

    private static Double optionalFinite(Object v, String what) {
        if (v == null) {
            return null;
        }
        return finite(v, what);
    }
}
