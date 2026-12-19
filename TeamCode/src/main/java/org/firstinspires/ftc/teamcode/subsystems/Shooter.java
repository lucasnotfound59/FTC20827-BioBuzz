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
    public static boolean TELEOP_ALWAYS_ON = false;
    public static boolean USE_VELOCITY = true;
    public static double SHOOT_POWER = 0.0;
    // Fixed speed in velocity mode; reference speed for gate readiness in power mode.
    public static double SHOOT_VELOCITY = 1450;
    // In velocity mode, choose between custom PIDF and the Hub's velocity controller.
    public static boolean USE_PIDF = true;
    // Custom PID gains produce motor power from ticks/s error. Tune in Panels;
    // Hub PIDF tuner coefficients are incompatible. Zeros leave the motor off.
    public static double VELOCITY_P = 0.012; //original 0.004
    public static double VELOCITY_I = 0;
    public static double VELOCITY_D = 0.0002;
    // Feedforward adds VELOCITY_F * target ticks/s to the PID power. Start near
    // 1 / (full-power ticks/s), e.g. 1 / 2800 ≈ 0.00036, then lower I.
    // Set VELOCITY_F to zero to tune feedback alone.
    public static double VELOCITY_F = 0.00043;//original 0.00036
    // Flag the encoders when they disagree by more than this fraction of the
    // faster reading; below the minimum speed the ratio is too noisy to judge.
    public static double ENCODER_MISMATCH_RATIO = 0.2;
    public static double ENCODER_CHECK_MIN_VELOCITY = 300;
    // isAtSpeed() passes when the measured speed is within this many ticks/s of the target.
    public static double OPEN_GATE_TOLERANCE = 200;
    public static double PRESHOOTER_POWER = 1.0; // Signed open-loop power, tunable in Panels.
    public static double PRESHOOTER_SLOW_POWER = 0.7;
    private final DcMotorEx shooterLeft;
    private final DcMotorEx shooterRight;
    private final DcMotor preShooter;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double commandedVelocity;
    private double commandedPower;
    private double measuredVelocity;
    private double integral;
    private double previousError;
    private boolean hasPreviousError;
    private boolean usingPidf;
    private boolean usingVelocity;
    private boolean flywheelRequested;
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

        usingPidf = USE_PIDF;
        usingVelocity = USE_VELOCITY;
        if (shooterLeft != null) {
            shooterLeft.setMode(flywheelRunMode());
        }
        if (shooterRight != null) {
            shooterRight.setMode(flywheelRunMode());
        }
        stop();
    }

    /** True when both flywheel motors are configured; false means the shooter is off the robot. */
    public boolean isAvailable() {
        return shooterLeft != null && shooterRight != null;
    }

    public void shoot() {
        shoot(SHOOT_VELOCITY);
    }

    public void shoot(double velocity) {
        shoot(velocity, USE_VELOCITY);
    }

    public void runAtFixedShootVelocity() {
        shoot(SHOOT_VELOCITY, true);
    }

    private void shoot(double velocity, boolean velocityMode) {
        if (!isAvailable()) {
            return;
        }
        updateControlMode(velocityMode);
        flywheelRequested = true;
        if (usingVelocity) {
            setVelocity(velocity);
        } else {
            double power = SHOOT_POWER;
            commandedPower = Double.isFinite(power) ? Math.max(-1.0, Math.min(1.0, power)) : 0.0;
            shooterLeft.setPower(commandedPower);
            shooterRight.setPower(commandedPower);
        }
    }

    // Call after checking shooter speed and opening the gate for feeding.
    public void runPreshooter() {
        setPreshooterPower(PRESHOOTER_POWER);
    }

    public void runPreshooterSlow() {
        setPreshooterPower(PRESHOOTER_SLOW_POWER);
    }

    private void setPreshooterPower(double power) {
        if (preShooter == null) {
            return;
        }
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
    private void setVelocity(double velocity) {
        if (!Double.isFinite(velocity) || velocity <= 0.0) {
            stop();
            return;
        }
        // Keep the PID history through small target changes from live distance tracking.
        if (commandedVelocity == 0.0 || Math.abs(velocity - commandedVelocity) > OPEN_GATE_TOLERANCE) {
            resetController();
        }
        commandedVelocity = velocity;
        if (!usingPidf) {
            shooterLeft.setVelocity(velocity);
            shooterRight.setVelocity(velocity);
        }
    }

    @Override
    public void periodic() {
        if (!isAvailable()) {
            return;
        }
        if (!isFlywheelRequested()) {
            return;
        }
        measuredVelocity = measureVelocity();
        if (!usingVelocity) {
            return;
        }
        if (!usingPidf) {
            shooterLeft.setVelocity(commandedVelocity);
            shooterRight.setVelocity(commandedVelocity);
            return;
        }

        double dt = Math.max(loopTimer.seconds(), 0.001);
        loopTimer.reset();
        double error = commandedVelocity - measuredVelocity;
        double slope = hasPreviousError ? (error - previousError) / dt : 0.0;
        double feedforward = VELOCITY_F * commandedVelocity;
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
            if (flywheelRunMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                shooterLeft.setPower(0.0);
                shooterRight.setPower(0.0);
            } else {
                // Use velocity consistently so SDK power caching cannot skip the stop.
                shooterLeft.setVelocity(0.0);
                shooterRight.setVelocity(0.0);
            }
        }
        commandedVelocity = 0.0;
        commandedPower = 0.0;
        flywheelRequested = false;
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

    private void updateControlMode(boolean velocityMode) {
        if (usingVelocity == velocityMode && usingPidf == USE_PIDF) {
            return;
        }
        // Stop in the old mode before switching, including live Panels changes.
        stopFlywheel();
        usingVelocity = velocityMode;
        usingPidf = USE_PIDF;
        shooterLeft.setMode(flywheelRunMode());
        shooterRight.setMode(flywheelRunMode());
    }

    private DcMotor.RunMode flywheelRunMode() {
        return usingVelocity && !usingPidf ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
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

    public double getCommandedPower() {
        return commandedPower;
    }

    public boolean isFlywheelRequested() {
        return flywheelRequested;
    }

    /** True when the measured velocity exceeds the gate-opening threshold for a positive target. */
    public boolean canOpenGate() {
        double reference = usingVelocity ? commandedVelocity : SHOOT_VELOCITY;
        return isAvailable() && reference > 0.0 && (usingVelocity || commandedPower > 0.0)
                && measuredVelocity > Math.max(0.0, reference - OPEN_GATE_TOLERANCE);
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
