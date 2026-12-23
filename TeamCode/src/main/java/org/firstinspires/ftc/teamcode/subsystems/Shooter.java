package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.jetbrains.annotations.NotNull;

/**
 * Owns the flywheel and preshooter motors.
 *
 * <p>Every motor is optional: when the shooter is off the robot (maintenance, turret-only
 * testing) a missing device disables just that part instead of crashing INIT. With no flywheel
 * motors {@link #isAvailable()} is false, nothing spins, and {@link #canOpenGate()} stays
 * false so the gate never feeds; the OpMode telemetry shows the disabled state.
 */
@Configurable
public final class Shooter extends SubsystemBase {
    // Shared velocity in encoder ticks per second; tune in Panels.
    public static double SHOOT_VELOCITY = 1470;
    // TeleOp: keep the flywheel at SHOOT_VELOCITY for the whole match instead of RB/RT spin-up.
    // Distance interpolation is not applied in always-on mode.
    public static boolean TELEOP_ALWAYS_ON = false;
    // Linear interpolation from robot-to-field-centre distance (inches) to flywheel ticks/s:
    // the farther from the field centre (70.75, 70.75), the higher the target. Own-half
    // positions span 0 in at the midline to ~100 in at the far corners.
    public static boolean USE_DISTANCE_VELOCITY = true;
    public static double NEAR_DISTANCE_IN = 15.0;
    public static double NEAR_SHOOT_VELOCITY = 1380.0;
    // SHOOT_1 sits ~58.8 in from the field centre: put the far calibration point there at
    // the measured 1490 ticks/s; farther positions hold 1490 (the ratio clamps at 1).
    public static double FAR_DISTANCE_IN = 58.8;
    public static double FAR_SHOOT_VELOCITY = 1490.0;
    public static double MIN_SHOOT_VELOCITY = 1300.0;
    public static double MAX_SHOOT_VELOCITY = 1600.0;
    // Target changes within this many ticks/s update the setpoint without resetting PID state,
    // so odometry noise while tracking distance does not wipe out the derivative term.
    public static double VELOCITY_RESET_THRESHOLD = 5.0;
    // True uses the custom PID below; false uses the Hub's existing velocity controller.
    public static boolean USE_PID = true;
    // Custom PID gains produce motor power from ticks/s error. Tune in Panels;
    // Hub PIDF tuner coefficients are incompatible. Zeros leave the motor off.
    public static double VELOCITY_P = 0.0043;//original 0.004
    public static double VELOCITY_I = 0;
    public static double VELOCITY_D = 0.0002;
    // Feedforward adds VELOCITY_F * target ticks/s to the PID power. Start near
    // 1 / (full-power ticks/s), e.g. 1 / 2800 ≈ 0.00036, then lower I.
    public static boolean USE_F = true;
    public static double VELOCITY_F = 0.00041;//original 0.00036
    // Flag the encoders when they disagree by more than this fraction of the
    // faster reading; below the minimum speed the ratio is too noisy to judge.
    public static double ENCODER_MISMATCH_RATIO = 0.2;
    public static double ENCODER_CHECK_MIN_VELOCITY = 300;
    // isAtSpeed() passes when the measured speed is within this many ticks/s of the target.
    public static double OPEN_GATE_TOLERANCE = 100;
    public static double PRESHOOTER_POWER = Intake.SHOOT_INTAKE_POWER; // Signed open-loop power, tunable in Panels.
    private final DcMotorEx shooterLeft;
    private final DcMotorEx shooterRight;
    private final DcMotor preShooter;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double commandedVelocity;
    private double measuredVelocity;
    private double integral;
    private double previousError;
    private boolean hasPreviousError;
    private boolean usingPid;
    private boolean usingF;
    private boolean encoderMismatch;

    public Shooter(@NotNull final HardwareMap hMap) {
        // tryGet returns null for a disconnected device so the OpMode still runs without it.
        shooterLeft = hMap.tryGet(DcMotorEx.class, "shooterLeft");
        shooterRight = hMap.tryGet(DcMotorEx.class, "shooterRight");
        preShooter = hMap.tryGet(DcMotor.class, "preShooter");

        if (shooterLeft != null) {
            shooterLeft.setDirection(DcMotorSimple.Direction.REVERSE);
            shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            shooterLeft.setPower(0.0);
        }
        if (shooterRight != null) {
            shooterRight.setDirection(DcMotorSimple.Direction.FORWARD);
            shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            shooterRight.setPower(0.0);
        }
        if (preShooter != null) {
            preShooter.setPower(0.0);
            preShooter.setDirection(DcMotorSimple.Direction.FORWARD);
            preShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            preShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        usingPid = USE_PID;
        usingF = USE_F;
        if (shooterLeft != null) {
            shooterLeft.setMode(usingPid ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                    : DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (shooterRight != null) {
            shooterRight.setMode(usingPid ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                    : DcMotor.RunMode.RUN_USING_ENCODER);
        }
        stop();
    }

    /** True when both flywheel motors are configured; false means the shooter is off the robot. */
    public boolean isAvailable() {
        return shooterLeft != null && shooterRight != null;
    }

    public void shoot() {
        setVelocity(SHOOT_VELOCITY);
    }

    /** TeleOp always-on: spin the flywheel at the fixed SHOOT_VELOCITY. */
    public void runAtFixedShootVelocity() {
        shoot();
    }

    // Call after checking shooter speed and opening the gate for feeding.
    public void runPreshooter() {
        if (preShooter == null) {
            return;
        }
        double power = PRESHOOTER_POWER;
        preShooter.setPower(Double.isFinite(power) ? Math.max(-1.0, Math.min(1.0, power)) : 0.0);
    }

    public void stopPreshooter() {
        if (preShooter == null) {
            return;
        }
        preShooter.setPower(0.0);
    }
    public void preshooterForIntake(){
        if (preShooter == null) {
            return;
        }
        preShooter.setPower(0.3);
    }
    public void preshooterForOuttake(){
        if (preShooter == null) {
            return;
        }
        preShooter.setPower(-0.5);
    }

    /**
     * Maps robot-to-field-centre distance (inches) to flywheel ticks/s with clamped linear
     * interpolation. Non-finite distances or an invalid Panels range fall back to {@link #SHOOT_VELOCITY}.
     */
    public double velocityForDistance(double distanceIn) {
        if (!USE_DISTANCE_VELOCITY || !Double.isFinite(distanceIn)
                || !Double.isFinite(NEAR_DISTANCE_IN) || !Double.isFinite(FAR_DISTANCE_IN)
                || FAR_DISTANCE_IN <= NEAR_DISTANCE_IN) {
            return SHOOT_VELOCITY;
        }
        double ratio = Math.max(0.0, Math.min(1.0,
                (distanceIn - NEAR_DISTANCE_IN) / (FAR_DISTANCE_IN - NEAR_DISTANCE_IN)));
        double velocity = NEAR_SHOOT_VELOCITY + ratio * (FAR_SHOOT_VELOCITY - NEAR_SHOOT_VELOCITY);
        if (!Double.isFinite(velocity)) {
            return SHOOT_VELOCITY;
        }
        return Math.max(MIN_SHOOT_VELOCITY, Math.min(MAX_SHOOT_VELOCITY, velocity));
    }

    public void setVelocity(double velocity) {
        if (!isAvailable() || !Double.isFinite(velocity)) {
            return;
        }
        updateControlMode();
        if (velocity <= 0.0) {
            stop();
            return;
        }
        if (Math.abs(velocity - commandedVelocity) > VELOCITY_RESET_THRESHOLD) {
            resetController();
        }
        commandedVelocity = velocity;
        if (!usingPid) {
            shooterLeft.setVelocity(velocity);
            shooterRight.setVelocity(velocity);
        }
    }

    @Override
    public void periodic() {
        if (!isAvailable()) {
            return;
        }
        updateControlMode();
        if (commandedVelocity == 0.0) {
            return;
        }
        measuredVelocity = measureVelocity();
        if (!usingPid) {
            shooterLeft.setVelocity(commandedVelocity);
            shooterRight.setVelocity(commandedVelocity);
            return;
        }
        if (usingF != USE_F) {
            // The integral was built for the old feedforward; start it fresh.
            usingF = USE_F;
            resetController();
        }

        double dt = Math.max(loopTimer.seconds(), 0.001);
        loopTimer.reset();
        double error = commandedVelocity - measuredVelocity;
        double slope = hasPreviousError ? (error - previousError) / dt : 0.0;
        double feedforward = usingF ? VELOCITY_F * commandedVelocity : 0.0;
        double base = feedforward + VELOCITY_P * error + VELOCITY_D * slope;
        double candidateIntegral = integral + error * dt;
        double trial = base + VELOCITY_I * candidateIntegral;

        // Integrate only when unsaturated or when the error unwinds saturation.
        if ((trial >= -1.0 && trial <= 1.0)
                || (trial > 1.0 && error < 0.0)
                || (trial < -1.0 && error > 0.0)) {
            integral = candidateIntegral;
        }
        if (VELOCITY_I == 0.0) {
            // Drop any integral left over from before I was set to zero.
            integral = 0.0;
        }
        double output = base + VELOCITY_I * integral;
        previousError = error;
        hasPreviousError = true;

        shooterLeft.setPower(Math.max(-1.0, Math.min(1.0, output)));
        shooterRight.setPower(Math.max(-1.0, Math.min(1.0, output)));
    }

    public void stop() {
        stopPreshooter();
        stopFlywheel();
    }

    public void stopFlywheel() {
        if (shooterLeft != null && shooterRight != null) {
            if (usingPid) {
                shooterLeft.setPower(0.0);
                shooterRight.setPower(0.0);
            } else {
                // Use velocity consistently so SDK power caching cannot skip the stop.
                shooterLeft.setVelocity(0.0);
                shooterRight.setVelocity(0.0);
            }
        }
        commandedVelocity = 0.0;
        measuredVelocity = 0.0;
        encoderMismatch = false;
        resetController();
    }

    /**
     * Both motors spin one flywheel, so their encoders should agree. When they
     * do not, an unplugged or dead encoder reads near zero, so trust the faster one.
     */
    private double measureVelocity() {
        double left = shooterLeft.getVelocity();
        double right = shooterRight.getVelocity();
        double faster = Math.max(Math.abs(left), Math.abs(right));
        encoderMismatch = faster >= ENCODER_CHECK_MIN_VELOCITY
                && Math.abs(left - right) > ENCODER_MISMATCH_RATIO * faster;
        if (!encoderMismatch) {
            return (left + right) / 2;
        }
        return Math.abs(left) >= Math.abs(right) ? left : right;
    }

    private void updateControlMode() {
        if (usingPid == USE_PID) {
            return;
        }
        // Stop in the old mode before switching, including live Panels changes.
        if (usingPid) {
            shooterLeft.setPower(0.0);
            shooterRight.setPower(0.0);
        } else {
            shooterLeft.setVelocity(0.0);
            shooterRight.setVelocity(0.0);
        }
        usingPid = USE_PID;
        shooterLeft.setMode(usingPid ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                : DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(usingPid ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                : DcMotor.RunMode.RUN_USING_ENCODER);
        resetController();
    }

    private void resetController() {
        integral = 0.0;
        previousError = 0.0;
        hasPreviousError = false;
        loopTimer.reset();
    }

    /** Requested velocity in ticks/s, not an RPM or motion measurement. */
    public double getCommandedVelocity() {
        return commandedVelocity;
    }

    /** True when the measured velocity exceeds the gate-opening threshold for a positive target. */
    public boolean canOpenGate() {
        return isAvailable() && commandedVelocity > 0.0
                && measuredVelocity > commandedVelocity - OPEN_GATE_TOLERANCE;
    }

    /** True while the two shooter encoders disagree; check the wiring. */
    public boolean isEncoderMismatch() {
        return encoderMismatch;
    }

    public double getLeftVelocity() {
        return shooterLeft == null ? Double.NaN : shooterLeft.getVelocity();
    }

    public double getRightVelocity() {
        return shooterRight == null ? Double.NaN : shooterRight.getVelocity();
    }

    public double getLeftPower() {
        return shooterLeft == null ? Double.NaN : shooterLeft.getPower();
    }

    public double getRightPower() {
        return shooterRight == null ? Double.NaN : shooterRight.getPower();
    }
}
