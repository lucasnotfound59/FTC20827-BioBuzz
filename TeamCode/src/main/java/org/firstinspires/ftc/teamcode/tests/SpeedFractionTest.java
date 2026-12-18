package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.DriveSpeed;
import org.firstinspires.ftc.teamcode.pedro.VelocityMecanum;
import org.firstinspires.ftc.teamcode.subsystems.Drive;

import java.util.ArrayList;
import java.util.List;

/** Wheels off the floor only. Measures unloaded tracking, never writes Pedro settings. */
@TeleOp(name = "TEST - Speed Fraction", group = "Testing")
public final class SpeedFractionTest extends LinearOpMode {
    private static final String[] NAMES = {Drive.FRONT_LEFT_NAME, Drive.FRONT_RIGHT_NAME,
            Drive.BACK_LEFT_NAME, Drive.BACK_RIGHT_NAME};
    private static final DcMotor.Direction[] DIRECTIONS = {Drive.FRONT_LEFT_DIRECTION,
            Drive.FRONT_RIGHT_DIRECTION, Drive.BACK_LEFT_DIRECTION, Drive.BACK_RIGHT_DIRECTION};
    private static final double MAX_ERROR = 0.05;
    private static final int SETTLE_MS = 1500;
    private static final int SAMPLE_MS = 1500;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final List<Stage> results = new ArrayList<>();
    private String failure;

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        for (int i = 0; i < motors.length; i++) {
            DcMotorEx motor = hardwareMap.get(DcMotorEx.class, NAMES[i]);
            motors[i] = motor;
            motor.setPower(0);
            motor.setDirection(DIRECTIONS[i]);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        showSpeedLimits();
        telemetry.addLine("Raise ALL wheels. START, then press A to run. B cancels.");
        telemetry.update();
        waitForStart();
        showSpeedLimits();
        telemetry.addLine("Wheels clear? A runs both directions (~80 s). B cancels.");
        telemetry.update();
        while (active() && gamepad1.a) sleep(20);
        while (active() && !gamepad1.a) sleep(20);
        if (!active()) return;

        try {
            for (int i = 0; i < motors.length && active(); i++) {
                checkEncoder(i);
            }
            if (active()) {
                for (DcMotorEx motor : motors) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                sweep(1);
                if (active()) sweep(-1);
            }
        } finally {
            for (DcMotorEx motor : motors) motor.setPower(0);
            for (DcMotorEx motor : motors) motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        showResults();
    }

    private void showResults() {
        int best = 0;
        int page = 0;
        for (int i = 0; i < results.size(); i++) {
            Stage stage = results.get(i);
            if (stage.percent < 0 && stage.passed()) {
                for (Stage forward : results) {
                    if (forward.percent == -stage.percent && forward.passed()) {
                        best = Math.max(best, forward.percent);
                    }
                }
            }
            if (stage.maxError() > results.get(page).maxError()) page = i;
        }
        boolean held = false;
        while (opModeIsActive()) {
            telemetry.addLine("Stopped. Unloaded results only.");
            if (failure != null) telemetry.addData("Aborted", failure);
            else if (best == 0) telemetry.addLine("No passing fraction in both directions.");
            else {
                telemetry.addData("Highest passing both ways", "%.2f (%.1f wheel RPM)", best / 100.0,
                        DriveSpeed.wheelRpm(DriveSpeed.TEST_MAX_TICKS_PER_SECOND * best / 100.0));
            }
            if (!results.isEmpty()) {
                int step = gamepad1.dpad_left ? -1 : gamepad1.dpad_right ? 1 : 0;
                if (!held && step != 0) page = (page + step + results.size()) % results.size();
                held = step != 0;
                Stage stage = results.get(page);
                telemetry.addData("D-pad L/R", "%d/%d | %+d%% %s", page + 1, results.size(),
                        stage.percent, stage.passed() ? "PASS" : "FAIL");
                telemetry.addData("Target", "%.1f wheel RPM", DriveSpeed.wheelRpm(stage.target));
                telemetry.addLine("Mean RPM | bias (+fast) | mean abs error | spread (SD)");
                for (int i = 0; i < motors.length; i++) {
                    double mean = stage.sum[i] / stage.samples;
                    double variance = stage.sumSquares[i] / stage.samples - mean * mean;
                    telemetry.addData(NAMES[i], "%.1f | %+.1f%% | %.1f%% | %.1f%%",
                            DriveSpeed.wheelRpm(mean * stage.target), (mean - 1) * 100,
                            stage.absoluteError[i] * 100 / stage.samples,
                            Math.sqrt(Math.max(0, variance)) * 100);
                }
            }
            telemetry.update();
            sleep(100);
        }
    }

    private void showSpeedLimits() {
        double max = DriveSpeed.TEST_MAX_TICKS_PER_SECOND;
        double full = max * VelocityMecanum.SPEED_FRACTION;
        telemetry.addData("Motor", "%.0f RPM, %.0f ticks/rev, %.0f:1 to wheel",
                DriveSpeed.MOTOR_MAX_RPM, DriveSpeed.MOTOR_TICKS_PER_REV, DriveSpeed.MOTOR_REVS_PER_WHEEL_REV);
        telemetry.addData("Test 1.00", "%.0f motor / %.1f wheel RPM, %.0f ticks/s",
                DriveSpeed.motorRpm(max), DriveSpeed.wheelRpm(max), max);
        telemetry.addData("Auto / TeleOp", "%.2f = %.0f motor / %.1f wheel RPM",
                VelocityMecanum.SPEED_FRACTION, DriveSpeed.motorRpm(full), DriveSpeed.wheelRpm(full));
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

    private static final class Stage {
        final int percent;
        final double target;
        // Signed target makes a positive bias mean "too fast" in either direction.
        final double[] sum = new double[4];
        final double[] sumSquares = new double[4];
        final double[] absoluteError = new double[4];
        int samples;

        Stage(int percent) {
            this.percent = percent;
            target = DriveSpeed.TEST_MAX_TICKS_PER_SECOND * percent / 100.0;
        }

        void record(int wheel, double ratio) {
            sum[wheel] += ratio;
            sumSquares[wheel] += ratio * ratio;
            absoluteError[wheel] += Math.abs(ratio - 1);
        }

        double maxError() {
            double worst = 0;
            for (double error : absoluteError) worst = Math.max(worst, error / samples);
            return worst;
        }

        boolean passed() {
            return maxError() <= MAX_ERROR;
        }
    }

    private void sweep(int sign) {
        for (int percent = 40; percent <= 100 && active(); percent += 5) {
            Stage stage = new Stage(sign * percent);
            for (DcMotorEx motor : motors) motor.setVelocity(stage.target);
            ElapsedTime timer = new ElapsedTime();
            double nextDisplay = 0;
            while (active() && timer.milliseconds() < SETTLE_MS + SAMPLE_MS) {
                double ms = timer.milliseconds();
                boolean sampling = ms >= SETTLE_MS;
                boolean display = ms >= nextDisplay;
                if (display) {
                    telemetry.addData("Test", "%+d%% %s | B cancels", stage.percent,
                            sampling ? "sampling" : "settling");
                    telemetry.addData("Target", "%.0f motor / %.1f wheel RPM | %.0f ticks/s",
                            DriveSpeed.motorRpm(stage.target), DriveSpeed.wheelRpm(stage.target), stage.target);
                }
                for (int i = 0; i < motors.length; i++) {
                    double actual = motors[i].getVelocity();
                    double ratio = actual / stage.target;
                    if (!Double.isFinite(ratio) || (ms >= 250 && (ratio < 0.2 || ratio > 1.5))) {
                        failure = NAMES[i] + " lost tracking at " + stage.percent + "%";
                        return;
                    }
                    if (sampling) stage.record(i, ratio);
                    if (display) {
                        telemetry.addData(NAMES[i], "%.0f motor / %.1f wheel RPM | %+.1f%%",
                                DriveSpeed.motorRpm(actual), DriveSpeed.wheelRpm(actual), (ratio - 1) * 100);
                    }
                }
                if (sampling) stage.samples++;
                if (display) {
                    telemetry.update();
                    nextDisplay = ms + 100;
                }
                sleep(20);
            }
            if (!active()) return;
            if (stage.samples < 8) {
                failure = "Too few samples at " + stage.percent + "%";
                return;
            }
            results.add(stage);
            // Continue past the 5% diagnostic threshold, but avoid increasing a severe mismatch.
            if (stage.maxError() > 0.25) {
                failure = "Tracking error above 25% at " + stage.percent + "%";
                return;
            }
        }
        for (DcMotorEx motor : motors) motor.setVelocity(0);
        awaitStandstill();
    }
}
