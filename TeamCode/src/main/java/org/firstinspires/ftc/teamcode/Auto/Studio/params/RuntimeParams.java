package org.firstinspires.ftc.teamcode.Auto.Studio.params;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.AutoProgram;
import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;

/**
 * Runtime parameter store with the three apply semantics:
 * <ul>
 *   <li>{@code live}: a new value is visible on the very next read;</li>
 *   <li>{@code nextNode}: the value is frozen for the running node and becomes
 *       effective when {@link #beginNode()} is called for the next node;</li>
 *   <li>{@code restart}: the value only takes effect after {@link #restart()}.</li>
 * </ul>
 */
public final class RuntimeParams {
    private final Map<String, ParamSpec> specs;
    /** Latest accepted values (source of truth for live params and pending promotions). */
    private final Map<String, Object> current = new LinkedHashMap<>();
    /** Values visible to nextNode/restart params for the running node. */
    private final Map<String, Object> snapshot = new LinkedHashMap<>();
    private final Map<String, Object> pendingNext = new LinkedHashMap<>();
    private final Map<String, Object> pendingRestart = new LinkedHashMap<>();

    public RuntimeParams(AutoProgram program) {
        this(program.params, program.paramValues);
    }

    public RuntimeParams(Map<String, ParamSpec> specs, Map<String, Object> overrides) {
        this.specs = Collections.unmodifiableMap(new LinkedHashMap<>(specs));
        for (ParamSpec spec : this.specs.values()) {
            current.put(spec.name, spec.normalize(spec.defaultValue));
        }
        if (overrides != null) {
            for (Map.Entry<String, Object> e : overrides.entrySet()) {
                ParamSpec spec = this.specs.get(e.getKey());
                if (spec == null) {
                    throw new IllegalArgumentException("unknown parameter '" + e.getKey() + "'");
                }
                current.put(e.getKey(), spec.normalize(e.getValue()));
            }
        }
        snapshot.putAll(current);
    }

    public Map<String, ParamSpec> specs() {
        return specs;
    }

    public ParamSpec spec(String name) {
        return specs.get(name);
    }

    public List<String> names() {
        return new ArrayList<>(specs.keySet());
    }

    /** Value currently observed by nodes (live: latest, nextNode/restart: node snapshot). */
    public Object currentValue(String name) {
        ParamSpec spec = specs.get(name);
        if (spec == null) {
            throw new IllegalArgumentException("unknown parameter '" + name + "'");
        }
        if (spec.apply == ParamSpec.Apply.LIVE) {
            return current.get(name);
        }
        return snapshot.get(name);
    }

    /** All parameters as currently observed by nodes; used by expression evaluation. */
    public Map<String, Object> currentView() {
        Map<String, Object> view = new LinkedHashMap<>();
        for (String name : specs.keySet()) {
            view.put(name, currentValue(name));
        }
        return Collections.unmodifiableMap(view);
    }

    /** Accept a runtime update, validate it and apply according to the param's apply mode. */
    public void set(String name, Object raw) {
        ParamSpec spec = specs.get(name);
        if (spec == null) {
            throw new IllegalArgumentException("unknown parameter '" + name + "'");
        }
        Object value;
        try {
            value = spec.normalize(raw);
        } catch (IllegalArgumentException e) {
            throw new IllegalArgumentException("parameter '" + name + "': " + e.getMessage());
        }
        switch (spec.apply) {
            case LIVE:
                current.put(name, value);
                break;
            case NEXT_NODE:
                if (value.equals(currentValue(name))) {
                    pendingNext.remove(name);
                } else {
                    pendingNext.put(name, value);
                }
                break;
            case RESTART:
                if (value.equals(current.get(name))) {
                    pendingRestart.remove(name);
                } else {
                    pendingRestart.put(name, value);
                }
                break;
            default:
                throw new IllegalStateException("unknown apply mode " + spec.apply);
        }
    }

    /** Called when a node starts: promote pending nextNode values and freeze the snapshot. */
    public void beginNode() {
        if (!pendingNext.isEmpty()) {
            current.putAll(pendingNext);
            pendingNext.clear();
        }
        snapshot.clear();
        snapshot.putAll(current);
    }

    /** Called when the program is explicitly restarted/rebuilt: promote restart (and nextNode) values. */
    public void restart() {
        if (!pendingNext.isEmpty()) {
            current.putAll(pendingNext);
            pendingNext.clear();
        }
        if (!pendingRestart.isEmpty()) {
            current.putAll(pendingRestart);
            pendingRestart.clear();
        }
        snapshot.clear();
        snapshot.putAll(current);
    }

    public boolean needsRestart() {
        return !pendingRestart.isEmpty();
    }

    public Map<String, Object> pendingNextValues() {
        return Collections.unmodifiableMap(new LinkedHashMap<>(pendingNext));
    }

    public Map<String, Object> pendingRestartValues() {
        return Collections.unmodifiableMap(new LinkedHashMap<>(pendingRestart));
    }

    /** Copy of the latest accepted values (live updates included; pending values excluded). */
    public Map<String, Object> currentValues() {
        return Collections.unmodifiableMap(new LinkedHashMap<>(current));
    }

    /** Structured per-parameter state for the params.state message. */
    public Map<String, Object> status() {
        List<Object> list = new ArrayList<>();
        boolean anyRestart = false;
        for (Map.Entry<String, ParamSpec> e : specs.entrySet()) {
            String name = e.getKey();
            ParamSpec spec = e.getValue();
            Map<String, Object> item = new LinkedHashMap<>();
            item.put("name", name);
            item.put("type", spec.type.jsonName());
            item.put("apply", spec.apply.jsonName());
            item.put("value", currentValue(name));
            Object pending = null;
            String state;
            if (spec.apply == ParamSpec.Apply.NEXT_NODE && pendingNext.containsKey(name)) {
                pending = pendingNext.get(name);
                state = "pending";
            } else if (spec.apply == ParamSpec.Apply.RESTART && pendingRestart.containsKey(name)) {
                pending = pendingRestart.get(name);
                state = "needsRestart";
                anyRestart = true;
            } else {
                state = "applied";
            }
            item.put("state", state);
            if (pending != null) {
                item.put("pending", pending);
            }
            list.add(item);
        }
        Map<String, Object> out = new LinkedHashMap<>();
        out.put("params", list);
        out.put("restartRequired", anyRestart);
        return out;
    }
}
