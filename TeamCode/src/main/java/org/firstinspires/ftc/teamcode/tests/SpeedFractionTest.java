package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.VelocityMecanum;
import org.firstinspires.ftc.teamcode.subsystems.Drive;

import java.util.Arrays;

/** Wheels off the floor only. Measures unloaded tracking, never writes Pedro settings. */
@TeleOp(name = "TEST - Speed Fraction", group = "Testing")
public final class SpeedFractionTest extends LinearOpMode {
    private static final String[] NAMES = {Drive.FRONT_LEFT_NAME, Drive.FRONT_RIGHT_NAME,
            Drive.BACK_LEFT_NAME, Drive.BACK_RIGHT_NAME};
    private static final DcMotor.Direction[] DIRECTIONS = {Drive.FRONT_LEFT_DIRECTION,
            Drive.FRONT_RIGHT_DIRECTION, Drive.BACK_LEFT_DIRECTION, Drive.BACK_RIGHT_DIRECTION};
    private static final double MAX_ERROR = 0.05;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final double[] fullSpeed = new double[4];
    private double commonRpm;
    private final String[] results = {"Forward pending", "Reverse pending"};
    private String failure;

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        // Match VelocityMecanum's common output shaft speed before SPEED_FRACTION.
        double commonRps = Double.POSITIVE_INFINITY;
        for (int i = 0; i < motors.length; i++) {
            DcMotorEx motor = hardwareMap.get(DcMotorEx.class, NAMES[i]);
            motors[i] = motor;
            motor.setPower(0);
            motor.setDirection(DIRECTIONS[i]);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            double ticks = motor.getMotorType().getTicksPerRev();
            double max = motor.getMotorType().getAchieveableMaxTicksPerSecond();
            if (!Double.isFinite(ticks) || !Double.isFinite(max) || ticks <= 0 || max <= 0) {
                throw new IllegalStateException("Check motor type for " + NAMES[i]);
            }
            commonRps = Math.min(commonRps, max / ticks);
            fullSpeed[i] = ticks;
        }
        commonRpm = commonRps * 60;
        for (int i = 0; i < motors.length; i++) fullSpeed[i] *= commonRps;
        showSpeedLimits();
        telemetry.addLine("Raise ALL wheels. START, then press A to run. B cancels.");
        telemetry.update();
        waitForStart();
        showSpeedLimits();
        telemetry.addLine("Wheels clear? Press A to run both directions. B cancels.");
        telemetry.update();
        while (active() && gamepad1.a) sleep(20);
        while (active() && !gamepad1.a) sleep(20);
        if (!active()) return;

        int best = 0;
        try {
            for (int i = 0; i < motors.length && active(); i++) {
                checkEncoder(i);
            }
            if (active()) {
                for (DcMotorEx motor : motors) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                int forward = sweep(1, 100);
                if (active() && forward > 0) best = sweep(-1, forward);
            }
        } finally {
            for (DcMotorEx motor : motors) motor.setPower(0);
            for (DcMotorEx motor : motors) motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        while (opModeIsActive()) {
            telemetry.addLine("Stopped. Unloaded results only.");
            showSpeedLimits();
            for (String result : results) telemetry.addLine(result);
            if (failure != null) telemetry.addData("Aborted", failure);
            else if (best == 0) telemetry.addLine("No passing fraction in both directions.");
            else {
                telemetry.addData("Highest passing SPEED_FRACTION", "%.2f", best / 100.0);
                telemetry.addData("Highest passing target", "%.1f RPM", commonRpm * best / 100.0);
                telemetry.addData("Try on floor first", "%.2f", Math.min(60, best - 10) / 100.0);
                telemetry.addLine("Verify in Pedro Driving Test. No settings changed.");
            }
            telemetry.update();
            sleep(100);
        }
    }

    private void showSpeedLimits() {
        telemetry.addData("Common max (1.00)", "%.1f RPM", commonRpm);
        telemetry.addData("Auto / TeleOp full command", "%.2f = %.1f RPM",
                VelocityMecanum.SPEED_FRACTION, commonRpm * VelocityMecanum.SPEED_FRACTION);
        for (int i = 0; i < motors.length; i++) {
            double rated = motors[i].getMotorType().getMaxRPM();
            double sdkMax = rated * motors[i].getMotorType().getAchieveableMaxRPMFraction();
            telemetry.addData(NAMES[i], "rated %.1f / SDK %.1f RPM | 1.00 %.0f ticks/s",
                    rated, sdkMax, fullSpeed[i]);
        }
    }

    private boolean active() {
        if (gamepad1.b && failure == null) failure = "B pressed";
        return failure == null && opModeIsActive();
    }

    private void checkEncoder(int wheel) {
        telemetry.addData("Checking encoder", NAMES[wheel]);
        telemetry.addLine("B cancels");
        telemetry.update();
        int[] start = new int[4];
        for (int i = 0; i < motors.length; i++) start[i] = motors[i].getCurrentPosition();
        ElapsedTime timer = new ElapsedTime();
        motors[wheel].setPower(0.20);
        while (active() && timer.milliseconds() < 350) sleep(15);
        motors[wheel].setPower(0);
        if (!active()) return;
        for (int i = 0; i < motors.length; i++) {
            int delta = motors[i].getCurrentPosition() - start[i];
            if (i == wheel ? delta < 5 : Math.abs(delta) >= 5) {
                failure = NAMES[wheel] + " powered, " + NAMES[i] + " moved " + delta
                        + " ticks. Check wiring, polarity and binding.";
                return;
            }
        }
        awaitStandstill();
    }

    private void awaitStandstill() {
        ElapsedTime timer = new ElapsedTime();
        while (active()) {
            boolean stopped = true;
            for (DcMotorEx motor : motors) stopped &= Math.abs(motor.getVelocity()) < 20;
            if (stopped) return;
            if (timer.seconds() > 2) {
                failure = "Wheels did not stop";
                return;
            }
            sleep(25);
        }
    }

    private int sweep(int sign, int limit) {
        int index = sign > 0 ? 0 : 1;
        String direction = sign > 0 ? "Forward" : "Reverse";
        int passed = 0;
        double[] errors = new double[4];
        double[] target = new double[4];
        for (int percent = 40; percent <= limit && active(); percent += 5) {
            Arrays.fill(errors, 0);
            for (int i = 0; i < motors.length; i++) {
                target[i] = sign * fullSpeed[i] * percent / 100.0;
                motors[i].setVelocity(target[i]);
            }
            ElapsedTime timer = new ElapsedTime();
            int samples = 0;
            while (active() && timer.milliseconds() < 1200) {
                double ms = timer.milliseconds();
                telemetry.addData(direction, "%.2f / %.2f   B cancels", percent / 100.0, limit / 100.0);
                telemetry.addData("Test target / common max", "%.1f / %.1f RPM",
                        sign * commonRpm * percent / 100.0, commonRpm);
                for (int i = 0; i < motors.length; i++) {
                    double actual = motors[i].getVelocity();
                    double ratio = actual / target[i];
                    if (!Double.isFinite(ratio) || (ms >= 250 && (ratio < 0.2 || ratio > 1.5))) {
                        failure = NAMES[i] + " lost tracking at " + percent + "%";
                        return 0;
                    }
                    if (ms >= 600) errors[i] += Math.abs(ratio - 1);
                    telemetry.addData(NAMES[i], "%.1f RPM | actual/target %.0f / %.0f ticks/s",
                            actual * commonRpm / fullSpeed[i], actual, target[i]);
                }
                if (ms >= 600) samples++;
                telemetry.update();
                sleep(20);
            }
            if (!active()) return 0;
            if (samples < 8) {
                failure = "Too few samples at " + percent + "%";
                return 0;
            }
            int worst = 0;
            for (int i = 1; i < motors.length; i++) {
                if (errors[i] > errors[worst]) worst = i;
            }
            double error = errors[worst] / samples;
            if (error <= MAX_ERROR) passed = percent;
            results[index] = String.format("%s passed %d%% | %d%% %s error %.1f%%",
                    direction, passed, percent, NAMES[worst], error * 100);
            if (error > MAX_ERROR) break;
        }
        for (DcMotorEx motor : motors) motor.setVelocity(0);
        awaitStandstill();
        return passed;
    }
}
