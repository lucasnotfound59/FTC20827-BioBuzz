package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.jetbrains.annotations.NotNull;

/**
 * Owns the intake motor and the two mirrored positional splitter servos.
 *
 * <p>The devices are optional: when the intake is off the robot (maintenance, testing without
 * it) a missing device disables just that part instead of crashing INIT. With no intake motor
 * {@link #isAvailable()} is false and power commands no-op. Splitter commands require both servos.
 */
@Configurable
public final class Intake extends SubsystemBase {
    // Shared commanded power, limited to [-1, 1] by setPower(); tune in Panels.
    public static double INTAKE_POWER = 1.0;
    // Shared shooting/feed power for every auto and TeleOp; collection uses INTAKE_POWER.
    public static double SHOOT_INTAKE_POWER = 1;
    // Holds collected POLLEN in the intake while driving to a shooting position.
    public static double INTAKE_SLOW_POWER = 1.0;
    public static double OUTTAKE_POWER = -1.0;
    // Initial position commands. Calibrate both endpoints for the installed linkage in Panels.
    public static double SPLITTER_DEPLOY_POSITION = 0.515;
    public static double SPLITTER_RETRACT_POSITION = 0.8;

    private final Servo splitterLeft;
    private final Servo splitterRight;
    private final DcMotorEx intake;
    private double commandedPower;

    public Intake(@NotNull final HardwareMap hMap) {
        // tryGet returns null for a disconnected device so the OpMode still runs without it.
        intake = hMap.tryGet(DcMotorEx.class, "intake");
        splitterLeft = hMap.tryGet(Servo.class, "splitterLeft");
        splitterRight = hMap.tryGet(Servo.class, "splitterRight");

        if (hasSplitter()) {
            splitterLeft.setDirection(Servo.Direction.FORWARD);
            splitterRight.setDirection(Servo.Direction.FORWARD);
            retractSplitter();
        }
        if (intake != null) {
            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        stop();
    }

    /** True when the intake motor is configured; false means the intake is off the robot. */
    public boolean isAvailable() {
        return intake != null;
    }

    public void runIntake() {
        setPower(INTAKE_POWER);
    }

    /** Shared feed power, independent of collection and loaded transport power. */
    public void runIntakeForShooting() {
        setPower(SHOOT_INTAKE_POWER);

    }

    public void runIntakeSlow() {
        setPower(INTAKE_SLOW_POWER);
    }

    public void runOuttake() {
        setPower(OUTTAKE_POWER);
    }

    public void setPower(double power) {
        if (intake == null) {
            return;
        }
        double limitedPower = Math.max(-1.0, Math.min(1.0, power));
        intake.setPower(limitedPower);
        commandedPower = limitedPower;
    }

    public void stop() {
        setPower(0.0);
    }

    public boolean deploySplitter() {
        return setSplitterPosition(SPLITTER_DEPLOY_POSITION);
    }

    public boolean retractSplitter() {
        return setSplitterPosition(SPLITTER_RETRACT_POSITION);
    }

    public double getSplitterPosition() {
        return hasSplitter() ? splitterLeft.getPosition() : Double.NaN;
    }

    private boolean setSplitterPosition(double position) {
        if (!hasSplitter() || !Double.isFinite(position)) {
            return false;
        }
        double limitedPosition = Math.max(0.0, Math.min(1.0, position));
        splitterLeft.setPosition(limitedPosition);
        splitterRight.setPosition(limitedPosition);
        return true;
    }

    private boolean hasSplitter() {
        return splitterLeft != null && splitterRight != null;
    }

    /** Last successfully written command, not a measurement of mechanism motion. */
    public double getCommandedPower() {
        return commandedPower;
    }

    public double getPower() {
        return intake == null ? Double.NaN : intake.getPower();
    }
}
