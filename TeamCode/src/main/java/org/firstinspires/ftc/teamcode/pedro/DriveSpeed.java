package org.firstinspires.ftc.teamcode.pedro;

/** Yellow Jacket 1:1 motor encoders, with a separate 12:1 reduction to each wheel. */
public final class DriveSpeed {
    public static final double MOTOR_MAX_RPM = 6000.0;
    public static final double MOTOR_TICKS_PER_REV = 28.0;
    public static final double MOTOR_REVS_PER_WHEEL_REV = 12.0;
    // Keep the previous 85% headroom factor, independent of the SDK's 60 RPM gearbox preset.
    public static final double TEST_MAX_TICKS_PER_SECOND =
            MOTOR_MAX_RPM * MOTOR_TICKS_PER_REV / 60.0 * 0.85;

    private DriveSpeed() {
    }

    public static double motorRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0 / MOTOR_TICKS_PER_REV;
    }

    public static double wheelRpm(double ticksPerSecond) {
        return motorRpm(ticksPerSecond) / MOTOR_REVS_PER_WHEEL_REV;
    }
}
