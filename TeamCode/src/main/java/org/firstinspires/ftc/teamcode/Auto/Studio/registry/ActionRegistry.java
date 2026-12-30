package org.firstinspires.ftc.teamcode.Auto.Studio.registry;

import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.firstinspires.ftc.teamcode.Auto.Studio.ir.ParamSpec;

/** Single registry of action descriptors and their factories. */
public final class ActionRegistry {
    public static final class Registered {
        public final ActionDescriptor descriptor;
        public final ActionFactory factory;

        Registered(ActionDescriptor descriptor, ActionFactory factory) {
            this.descriptor = descriptor;
            this.factory = factory;
        }
    }

    private final Map<String, Registered> entries = new LinkedHashMap<>();

    public void register(ActionDescriptor descriptor, ActionFactory factory) {
        if (entries.containsKey(descriptor.id)) {
            throw new IllegalArgumentException("duplicate action id '" + descriptor.id + "'");
        }
        entries.put(descriptor.id, new Registered(descriptor, factory));
    }

    /** Descriptor-only registration (used by tests and tooling that need no hardware). */
    public void registerDescriptor(ActionDescriptor descriptor) {
        register(descriptor, null);
    }

    public boolean has(String id) {
        return entries.containsKey(id);
    }

    public Registered get(String id) {
        return entries.get(id);
    }

    public ActionDescriptor descriptor(String id) {
        Registered r = entries.get(id);
        return r == null ? null : r.descriptor;
    }

    public Collection<Registered> all() {
        return entries.values();
    }

    public List<Object> descriptorsJson() {
        List<Object> list = new ArrayList<>();
        for (Registered r : entries.values()) {
            list.add(r.descriptor.toJsonMap());
        }
        return list;
    }

    public static ParamSpec num(String name, double def, double min, double max, ParamSpec.Apply apply, String unit) {
        return new ParamSpec(name, ParamSpec.Type.NUMBER, def, min, max, null, unit, null, apply, null, ParamSpec.Ref.NONE);
    }

    public static ParamSpec integer(String name, long def, double min, double max, ParamSpec.Apply apply, String unit) {
        return new ParamSpec(name, ParamSpec.Type.INTEGER, def, min, max, null, unit, null, apply, null, ParamSpec.Ref.NONE);
    }

    public static ParamSpec bool(String name, boolean def, ParamSpec.Apply apply) {
        return new ParamSpec(name, ParamSpec.Type.BOOLEAN, def, null, null, null, null, null, apply, null, ParamSpec.Ref.NONE);
    }

    public static ParamSpec string(String name, String def, ParamSpec.Apply apply, ParamSpec.Ref ref) {
        return new ParamSpec(name, ParamSpec.Type.STRING, def, null, null, null, null, null, apply, null,
                ref == null ? ParamSpec.Ref.NONE : ref);
    }

    public static ParamSpec enumSpec(String name, String def, List<String> options, ParamSpec.Apply apply) {
        return new ParamSpec(name, ParamSpec.Type.ENUM, def, null, null, null, null, options, apply, null, ParamSpec.Ref.NONE);
    }
}
