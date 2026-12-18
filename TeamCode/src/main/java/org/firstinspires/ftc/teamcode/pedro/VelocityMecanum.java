package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Arrays;
import java.util.Locale;
import java.util.Map;

/** Converts Pedro's normalized wheel commands to encoder velocity targets. */
public final class VelocityMecanum extends Mecanum {
    // Leave headroom below the configured motor-type speed for loaded wheels.
    public static final double SPEED_FRACTION = 0.8;

    private final DcMotorEx[] motors;
    private static final String[] RPM_LABELS = {"FL RPM", "FR RPM", "BL RPM", "BR RPM"};
    private final String[] rpmReadings = new String[4];
    private long nextRpmSample;
    private final double[] fullCommandTicksPerSecond = new double[4];
    private DrivePowers command = DrivePowers.zero();
    private double powerScale = 1.0;
    private boolean velocityActive;

    VelocityMecanum(HardwareMap hardwareMap, MecanumConfig config) {
        super(hardwareMap, config);
        // Pedro's mixer order is front left, front right, back left, back right.
        motors = new DcMotorEx[]{
                hardwareMap.get(DcMotorEx.class, config.frontLeftName.get()),
                hardwareMap.get(DcMotorEx.class, config.frontRightName.get()),
                hardwareMap.get(DcMotorEx.class, config.backLeftName.get()),
                hardwareMap.get(DcMotorEx.class, config.backRightName.get())
        };

        double maxRevolutionsPerSecond = Double.POSITIVE_INFINITY;
        for (DcMotorEx motor : motors) {
            motor.setPower(0.0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            double ticksPerRev = motor.getMotorType().getTicksPerRev();
            double maxTicksPerSecond = motor.getMotorType().getAchieveableMaxTicksPerSecond();
            if (!(ticksPerRev > 0.0 && maxTicksPerSecond > 0.0
                    && Double.isFinite(ticksPerRev) && Double.isFinite(maxTicksPerSecond))) {
                throw new IllegalStateException("Configure the motor type for " + motor.getDeviceName());
            }
            maxRevolutionsPerSecond = Math.min(maxRevolutionsPerSecond, maxTicksPerSecond / ticksPerRev);
        }
        for (int i = 0; i < motors.length; i++) {
            fullCommandTicksPerSecond[i] = SPEED_FRACTION * maxRevolutionsPerSecond
                    * motors[i].getMotorType().getTicksPerRev();
        }
    }

    @Override
    public double[] computeWheelPowersUnnormalized(DrivePowers powers) {
        // Compensate for the mirrored mecanum roller layout.
        return super.computeWheelPowersUnnormalized(
                new DrivePowers(powers.forward(), -powers.strafe(), powers.turn()));
    }

    @Override
    public void applyDrive(DrivePowers powers) {
        double[] mixed = computeWheelPowersUnnormalized(powers);
        double peak = 0.0;
        for (double wheel : mixed) {
            peak = Math.max(peak, Math.abs(wheel));
        }
        if (peak <= config.powerThreshold.get()) {
            releaseVelocity();
            return;
        }

        command = powers;
        powerScale = 1.0 / Math.max(1.0, peak);
        if (!velocityActive) {
            velocityActive = true;
            for (DcMotorEx motor : motors) {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }
        for (int i = 0; i < motors.length; i++) {
            wheelPowers[i] = mixed[i] * powerScale;
            motors[i].setVelocity(wheelPowers[i] * fullCommandTicksPerSecond[i]);
        }
    }

    @Override
    public void stop(boolean brake) {
        setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        releaseVelocity();
    }

    /** Limit encoder reads to 10 Hz while keeping all four values on every telemetry frame. */
    public void addWheelTelemetry(Telemetry telemetry) {
        long now = System.nanoTime();
        if (nextRpmSample == 0 || now - nextRpmSample >= 0) {
            for (int i = 0; i < motors.length; i++) {
                double toRpm = 60.0 / motors[i].getMotorType().getTicksPerRev();
                double target = wheelPowers[i] * fullCommandTicksPerSecond[i] * toRpm;
                double actual = motors[i].getVelocity() * toRpm;
                rpmReadings[i] = String.format(Locale.US, "Target %.1f / Actual %.1f", target, actual);
            }
            nextRpmSample = now + 100_000_000L;
        }
        for (int i = 0; i < motors.length; i++) {
            telemetry.addData(RPM_LABELS[i], rpmReadings[i]);
        }
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> debug = super.debug();
        debug.put("forward", command.forward());
        debug.put("strafe", command.strafe());
        debug.put("turn", command.turn());
        debug.put("powerScale", powerScale);
        return debug;
    }

    private void releaseVelocity() {
        if (velocityActive) {
            for (DcMotorEx motor : motors) {
                // Let Pedro's FLOAT/BRAKE selection govern zero output.
                motor.setPower(0.0);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
        }
        velocityActive = false;
        command = DrivePowers.zero();
        powerScale = 1.0;
        Arrays.fill(wheelPowers, 0.0);
    }
}
