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
    public static double SHOOT_VELOCITY = 1450;
    // TeleOp: keep the flywheel at SHOOT_VELOCITY for the whole match instead of RB/RT spin-up.
    // Distance-based targets come from utils/ShotSpeedCalibration (CELL distance, piecewise
    // linear over any number of measured points), not from this class.
    public static boolean TELEOP_ALWAYS_ON = false;
    public static double VELOCITY_RESET_THRESHOLD = 5.0;
    // True uses the custom PID below; false uses the Hub's existing velocity controller.
    public static boolean USE_PID = true;
    // Custom PID gains produce motor power from ticks/s error. Tune in Panels;
    // Hub PIDF tuner coefficients are incompatible. Zeros leave the motor off.
    public static double VELOCITY_P = 0.012; //original 0.004
    public static double VELOCITY_I = 0;
    public static double VELOCITY_D = 0.0002;
    // Feedforward adds VELOCITY_F * target ticks/s to the PID power. Start near
    // 1 / (full-power ticks/s), e.g. 1 / 2800 ≈ 0.00036, then lower I.
    public static boolean USE_F = true;
    public static double VELOCITY_F = 0.00043;//original 0.00036
    // Flag the encoders when they disagree by more than this fraction of the
    // faster reading; below the minimum speed the ratio is too noisy to judge.
    public static double ENCODER_MISMATCH_RATIO = 0.2;
    public static double ENCODER_CHECK_MIN_VELOCITY = 300;
    // Allow this much speed loss below a positive target before closing the gate.
    public static double OPEN_GATE_TOLERANCE = 200;
    public static double PRESHOOTER_POWER = Intake.SHOOT_INTAKE_POWER; // Signed open-loop power, tunable in Panels.
    public static double PRESHOOTER_SLOW_POWER = 0.7; // RB spin-up: hold balls in without full feed.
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

        configureFlywheelMotor(shooterLeft, DcMotorSimple.Direction.REVERSE);
        configureFlywheelMotor(shooterRight, DcMotorSimple.Direction.FORWARD);
        if (preShooter != null) {
            preShooter.setPower(0.0);
            preShooter.setDirection(DcMotorSimple.Direction.FORWARD);
            preShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            preShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        usingPid = USE_PID;
        usingF = USE_F;
        applyFlywheelMode();
        stop();
    }

    private static void configureFlywheelMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        if (motor != null) {
            motor.setDirection(direction);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0.0);
        }
    }

    private void applyFlywheelMode() {
        DcMotor.RunMode mode = usingPid ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                : DcMotor.RunMode.RUN_USING_ENCODER;
        if (shooterLeft != null) {
            shooterLeft.setMode(mode);
        }
        if (shooterRight != null) {
            shooterRight.setMode(mode);
        }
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
        setPreshooterPower(PRESHOOTER_POWER);
    }

    /** RB spin-up: run the preshooter slowly so held balls cannot roll back out. */
    public void runPreshooterSlow() {
        setPreshooterPower(PRESHOOTER_SLOW_POWER);
    }

    public void stopPreshooter() {
        setPreshooterPower(0.0);
    }

    public void preshooterForIntake() {
        setPreshooterPower(0.3);
    }

    public void preshooterForOuttake() {
        setPreshooterPower(-0.5);
    }

    private void setPreshooterPower(double power) {
        if (preShooter != null) {
            preShooter.setPower(Double.isFinite(power) ? Math.max(-1.0, Math.min(1.0, power)) : 0.0);
        }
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
            setFlywheelVelocity(velocity);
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
            setFlywheelVelocity(commandedVelocity);
            return;
        }
        setFlywheelPower(calculatePidPower());
    }

    private double calculatePidPower() {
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

        return Math.max(-1.0, Math.min(1.0, output));
    }

    private void setFlywheelPower(double power) {
        shooterLeft.setPower(power);
        shooterRight.setPower(power);
    }

    private void setFlywheelVelocity(double velocity) {
        shooterLeft.setVelocity(velocity);
        shooterRight.setVelocity(velocity);
    }

    public void stop() {
        stopPreshooter();
        stopFlywheel();
    }

    public void stopFlywheel() {
        if (isAvailable()) {
            stopFlywheelMotors();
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

    // Stop through the active control mode so SDK power caching cannot skip the stop.
    private void stopFlywheelMotors() {
        if (usingPid) {
            setFlywheelPower(0.0);
        } else {
            setFlywheelVelocity(0.0);
        }
    }

    private void updateControlMode() {
        if (usingPid == USE_PID) {
            return;
        }
        stopFlywheelMotors();
        usingPid = USE_PID;
        applyFlywheelMode();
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
                && measuredVelocity > Math.max(0.0, commandedVelocity - OPEN_GATE_TOLERANCE);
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
