package org.firstinspires.ftc.teamcode.utils;

/** Runs independent shutdown steps in order, preserving failures for the OpMode to report. */
public final class StopActions {
    private StopActions() {
    }

    public static void runAll(Runnable... steps) {
        RuntimeException first = null;
        for (Runnable step : steps) {
            try {
                step.run();
            } catch (RuntimeException failure) {
                if (first == null) {
                    first = failure;
                } else if (failure != first) {
                    first.addSuppressed(failure);
                }
            }
        }
        if (first != null) {
            throw first;
        }
    }
}
