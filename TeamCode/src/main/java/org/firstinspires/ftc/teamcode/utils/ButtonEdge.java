package org.firstinspires.ftc.teamcode.utils;

/** One instance per button. Sample once per loop, including loops that ignore the press. */
public final class ButtonEdge {
    private boolean wasHeld;

    public boolean pressed(boolean held) {
        boolean rising = held && !wasHeld;
        wasHeld = held;
        return rising;
    }
}
