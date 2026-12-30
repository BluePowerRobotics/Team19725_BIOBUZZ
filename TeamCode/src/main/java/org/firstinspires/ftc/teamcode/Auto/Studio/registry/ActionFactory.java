package org.firstinspires.ftc.teamcode.Auto.Studio.registry;

/** Builds a node action from resolved arguments; must only set instance state. */
public interface ActionFactory {
    NodeAction create(ActionArgs args);
}
