package org.firstinspires.ftc.teamcode.Auto.Studio.registry;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;

/** Pure data metadata for one action id; shared by UI, validator, runtime and codegen. */
public final class ActionDescriptor {
    public final String id;
    public final String title;
    public final String category;
    public final String description;
    public final List<ParamSpec> params;
    public final List<String> events;

    public ActionDescriptor(String id, String title, String category, String description,
                            List<ParamSpec> params, List<String> events) {
        this.id = id;
        this.title = title;
        this.category = category;
        this.description = description;
        this.params = params == null ? Collections.<ParamSpec>emptyList()
                : Collections.unmodifiableList(new ArrayList<>(params));
        this.events = events == null ? Collections.<String>emptyList()
                : Collections.unmodifiableList(new ArrayList<>(events));
    }

    public ParamSpec param(String name) {
        for (ParamSpec p : params) {
            if (p.name.equals(name)) {
                return p;
            }
        }
        return null;
    }

    public Map<String, Object> toJsonMap() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("id", id);
        m.put("title", title);
        m.put("category", category);
        m.put("description", description);
        List<Object> ps = new ArrayList<>();
        for (ParamSpec p : params) {
            ps.add(p.toJsonMap(true));
        }
        m.put("params", ps);
        m.put("events", new ArrayList<>(events));
        return m;
    }
}
