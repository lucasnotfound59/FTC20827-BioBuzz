package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.jetbrains.annotations.NotNull;

/**
 * Turret aim arbitration: the Pedro pose is the primary bearing, the Limelight bolted to the
 * turret is a second opinion that takes over only when the two disagree and the camera can be
 * trusted.
 *
 * <p><b>Why a second opinion.</b> {@link Turret#aimAt} takes the bearing from the odometry pose.
 * That bearing is exact when the pose is, but a bad INIT seed or slow OctoQuad drift rotates every
 * bearing it produces, and nothing in the drivetrain can notice. The camera can: it rides the
 * turret, so {@link LimelightAprilTags#getAimYawErrorDeg} is already the turret error and needs no
 * pose at all. The two are therefore never mutually exclusive - every loop reads both and picks
 * one - and odometry stays primary because it is continuous, quiet and needs no visible tag.
 *
 * <p><b>Making the two comparable.</b> The camera sees the error relative to where the turret
 * actually points, so the camera bearing is {@code actual turret angle + yaw error}. It only
 * becomes comparable with the odometry bearing once the turret has held still for
 * {@link #TURRET_SETTLE_MS}: a usable frame is never older than
 * {@link LimelightAprilTags#MAX_RESULT_AGE_MS}, so a frame that arrives after the settle time was
 * captured with the turret already where it was commanded. A slewing turret would otherwise look
 * exactly like a disagreement. {@link #TAG_AIM_OFFSET_DEG} then bridges the two references, since
 * the camera centres a tag while the odometry target is the CELL opening.
 *
 * <p><b>Hysteresis.</b> An override starts at {@link #DISAGREE_OVERRIDE_DEG} and ends only after
 * the disagreement has stayed inside {@link #REJOIN_DEG} for {@link #REJOIN_HOLD_MS}, so a briefly
 * noisy frame cannot flicker the turret between two bearings. Whenever the camera reading is not
 * trustworthy the odometry bearing is used unchanged: the camera may improve on odometry, but it
 * must never be the reason the turret stops aiming. The one exception is an override that is
 * already active: it is held for {@link #OVERRIDE_HOLD_MS} when the camera cannot confirm it, so
 * the override's own turret movement cannot bounce the aim back to the bearing it just corrected.
 *
 * <p><b>Localizer reorientation.</b> {@link #getVisionHeadingDeg} shows how the Limelight's field
 * pose could reseed the odometry heading, and {@link #reorientedPose} builds the replacement pose
 * once the estimate is stable. It is a demonstration, off by default
 * ({@link #DEMO_LOCALIZER_REORIENT}): it needs the Limelight field map and camera pose configured
 * for this robot, its field frame converted to the Pedro frame
 * ({@link #REORIENT_FIELD_YAW_OFFSET_DEG}), and a wrong reseed corrupts every later pose, which is
 * worse than the drift it fixes. Read its comments before enabling it on the robot.
 */
@Configurable
public final class TurretAim {
    /** Which bearing the turret is following. */
    public enum Source {
        /** No usable bearing: the last command stands. */
        NONE,
        /** The Pedro pose decided the bearing. */
        ODOMETRY,
        /** The Limelight overrode a disagreeing odometry bearing. */
        LIMELIGHT,
        /** Aiming by hand: locked to the robot front, or back at the held home position. */
        MANUAL
    }

    // ---------- Voting between the two bearings ----------
    // Off makes the turret pure odometry again, without touching the camera.
    public static boolean VISION_OVERRIDE_ENABLED = true;
    // A disagreement at or above this is treated as bad odometry and overridden when the camera
    // reading is trustworthy. Below it, odometry keeps the turret.
    public static double DISAGREE_OVERRIDE_DEG = 4.0;
    // An active override ends only once the disagreement stays this small for REJOIN_HOLD_MS.
    public static double REJOIN_DEG = 1.0;
    public static long REJOIN_HOLD_MS = 400;
    // An active override is held this long through a stretch with no usable camera reading, for
    // example while the override's own command moves the turret. Without it an override would undo
    // itself: the move trips the settle gate, the camera would look unusable, the turret would fall
    // back to the same bad odometry bearing, and that disagreement would trigger the override again.
    public static long OVERRIDE_HOLD_MS = 1500;

    // ---------- Trusting the camera reading ----------
    // The angle that centres a tag minus the angle that points at the CELL opening. Measure it on
    // the robot: park on a pose whose odometry is trusted, aim at one CELL and copy
    // getDisagreementDeg() here. 0 assumes the tag cluster is the opening centre. Keep it below
    // DISAGREE_OVERRIDE_DEG, or an uncalibrated offset looks like bad odometry on every good pose.
    public static double TAG_AIM_OFFSET_DEG = 0.0;
    // Range gate, inches: too close or too far and the tag pose is not worth a control decision.
    public static double MIN_RANGE_IN = 20.0;
    public static double MAX_RANGE_IN = 140.0;
    // The camera bearing has to repeat within this spread over this many loop samples.
    public static int STABLE_SAMPLES = 4;
    public static double STABLE_SPREAD_DEG = 0.6;
    // The turret has to have held its command this long before its angle is trusted, and this must
    // stay above LimelightAprilTags.MAX_RESULT_AGE_MS for the frame to be younger than the command.
    public static long TURRET_SETTLE_MS = 400;
    // A command that moves the turret more than this restarts the settle timer: frames captured
    // while it slews no longer match the commanded angle.
    public static double SETTLE_STEP_DEG = 5.0;
    // Do not resend a bearing this close to the last one, so vision noise cannot buzz the servo.
    public static double COMMAND_DEADBAND_DEG = 0.25;

    // ---------- Localizer reorientation demonstration ----------
    // OFF by default. A bad reseed is worse than the drift it fixes, so this stays a deliberate,
    // button-held action on a robot whose Limelight field map has been checked.
    public static boolean DEMO_LOCALIZER_REORIENT = false;
    // The camera mount is calibrated for one turret angle, so the field pose is only the robot's
    // near that angle. Degrees from straight ahead.
    public static double REORIENT_MAX_TURRET_DEG = 2.0;
    // The Limelight's field map defines its own frame, whose axes are not the Pedro frame used by
    // every pose in this project (Limelight's "Field Space (FTC)" puts the origin at the field
    // centre; Pedro puts it at a corner). Degrees added to the camera heading to express it in the
    // Pedro frame; measure it once on a validated map, e.g. with the robot square to a wall.
    public static double REORIENT_FIELD_YAW_OFFSET_DEG = 0.0;
    // Only correct drift, not a gross disagreement: outside this band the map or the tag is wrong,
    // and trusting it would be worse than leaving the odometry alone. Degrees.
    public static double REORIENT_MIN_RESIDUAL_DEG = 3.0;
    public static double REORIENT_MAX_RESIDUAL_DEG = 20.0;
    // The heading estimate has to repeat within this spread over this many loop samples before a
    // reseed is allowed.
    public static double REORIENT_STABLE_SPREAD_DEG = 0.5;
    public static int REORIENT_STABLE_SAMPLES = 5;

    private static final double METERS_TO_INCHES = 39.3701;
    private static final int MAX_STABLE_SAMPLES = 16;

    private final Turret turret;
    private final LimelightAprilTags limelight;
    private final ElapsedTime sinceCommand = new ElapsedTime();
    private final ElapsedTime sinceRejoinBand = new ElapsedTime();
    private final ElapsedTime sinceVisionReliable = new ElapsedTime();
    private final double[] recentVisionAngles = new double[MAX_STABLE_SAMPLES];
    private int sampleCount;
    private final double[] recentHeadings = new double[MAX_STABLE_SAMPLES];
    private int headingSampleCount;

    private Source source = Source.MANUAL;
    private double odometryAngleDeg = Double.NaN;
    private double visionAngleDeg = Double.NaN;
    private double disagreementDeg = Double.NaN;
    private boolean visionReliable;

    public TurretAim(@NotNull final Turret turret, @NotNull final LimelightAprilTags limelight) {
        this.turret = turret;
        this.limelight = limelight;
        sinceCommand.reset();
    }

    // ---------- Aiming ----------

    /**
     * Aims the turret at {@code target} for this alliance, using the CELL the target belongs to.
     * Call it once per loop while a shot is requested; {@link #returnHome()} takes over otherwise.
     */
    public void aimAt(@NotNull final Alliance alliance, final Pose robotPose, final Pose target,
                      @NotNull final LimelightAprilTags.Cell cell) {
        odometryAngleDeg = turret.angleTo(robotPose, target);
        updateVisionAngle(alliance, cell);
        updateSource();
        commandForSource();
    }

    /** Locks the turret to the robot front (D-pad left while a shot is requested). */
    public void lockFront() {
        turret.lockTurret();
        clear(Source.MANUAL);
    }

    /** Sends the turret back to its held home position; also used whenever no shot is requested. */
    public void returnHome() {
        turret.returnHome();
        clear(Source.MANUAL);
    }

    // ---------- Reading the fusion ----------

    /** Turret angle the camera sees, measured if the feedback wire is calibrated, else commanded. */
    public double getActualAngleDegrees() {
        final double measured = turret.getMeasuredAngleDegrees();
        return Double.isFinite(measured) ? measured : turret.getCommandedAngleDegrees();
    }

    public Source getSource() {
        return source;
    }

    /** Bearing the Pedro pose asked for, or NaN without a usable pose. */
    public double getOdometryAngleDeg() {
        return odometryAngleDeg;
    }

    /** Bearing the camera asked for, or NaN when it was not usable or not stable. */
    public double getVisionAngleDeg() {
        return visionAngleDeg;
    }

    /** Vision minus odometry bearing, in degrees; NaN while either side is unknown. */
    public double getDisagreementDeg() {
        return disagreementDeg;
    }

    /** True when the camera reading passed every gate in the last {@link #aimAt} call. */
    public boolean isVisionReliable() {
        return visionReliable;
    }

    // ---------- Localizer reorientation demonstration ----------

    /**
     * Heading, in degrees, that the Limelight field pose implies; NaN unless the reading is safe
     * to use. Requires a fresh field pose with at least one tag, one of this alliance's tags
     * visible, no tip in progress (a tipping HIVE moves its tags) and the turret within
     * {@link #REORIENT_MAX_TURRET_DEG} of its calibration angle (the camera rides the turret, so
     * the field pose is only the robot's pose at that angle).
     *
     * <p>The result is converted to the Pedro frame used by every pose in this project with
     * {@link #REORIENT_FIELD_YAW_OFFSET_DEG}: the Limelight's field map has its own origin and
     * axes, and only the yaw survives that change of origin. The pose's x and y are deliberately
     * not exposed: the BIOBUZZ tags move with the HIVE, so they cannot seed a field position,
     * while the yaw is independent of that motion.
     */
    public double getVisionHeadingDeg(@NotNull final Alliance alliance) {
        if (limelight.getFieldPoseTagCount() < 1) {
            return Double.NaN;
        }
        final Pose3D fieldPose = limelight.getRobotPoseFieldSpace();
        if (fieldPose == null) {
            return Double.NaN;
        }
        final double turretAngleDeg = getActualAngleDegrees();
        if (!Double.isFinite(turretAngleDeg)
                || Math.abs(turretAngleDeg) > REORIENT_MAX_TURRET_DEG) {
            return Double.NaN;
        }
        if (limelight.getTiltPrediction() == LimelightAprilTags.TiltPrediction.TILTING) {
            return Double.NaN;
        }
        if (limelight.getAllianceTagCount(alliance) < 1) {
            return Double.NaN;
        }
        final double fieldYawDeg =
                Math.toDegrees(fieldPose.getOrientation().getYaw(AngleUnit.RADIANS));
        if (!Double.isFinite(fieldYawDeg)) {
            return Double.NaN;
        }
        // The field pose assumes the camera sits at its calibrated angle on the robot; the turret
        // angle is how far it actually is from that. The map's frame is then converted to Pedro's.
        return AngleUnit.normalizeDegrees(
                fieldYawDeg - turretAngleDeg + REORIENT_FIELD_YAW_OFFSET_DEG);
    }

    /**
     * The same heading, but NaN unless it differs from {@code odometryHeadingDeg} by between
     * {@link #REORIENT_MIN_RESIDUAL_DEG} and {@link #REORIENT_MAX_RESIDUAL_DEG}: only a drift-sized
     * disagreement is worth reseeding, and a large one means the map or the tag is wrong.
     */
    public double getVisionHeadingDeg(@NotNull final Alliance alliance,
                                      final double odometryHeadingDeg) {
        final double visionHeadingDeg = getVisionHeadingDeg(alliance);
        if (!Double.isFinite(visionHeadingDeg) || !Double.isFinite(odometryHeadingDeg)) {
            return Double.NaN;
        }
        final double residualDeg =
                Math.abs(AngleUnit.normalizeDegrees(visionHeadingDeg - odometryHeadingDeg));
        if (residualDeg < REORIENT_MIN_RESIDUAL_DEG
                || residualDeg > REORIENT_MAX_RESIDUAL_DEG) {
            return Double.NaN;
        }
        return visionHeadingDeg;
    }

    /**
     * DEMONSTRATION: {@code odometryPose} with its heading replaced by the camera heading, once
     * the estimate has repeated within {@link #REORIENT_STABLE_SPREAD_DEG} over
     * {@link #REORIENT_STABLE_SAMPLES} calls; null while it is not usable yet. Call it every loop
     * while the driver holds the demonstration button and {@link #resetReorientSamples()} when the
     * button is released.
     *
     * <p>Heading only, by design: the BIOBUZZ tags move with the HIVE, so their field position
     * cannot seed a pose, while the yaw is independent of that motion. The caller owns the pose it
     * came from and decides whether reseeding it is safe right now.
     */
    public Pose reorientedPose(@NotNull final Alliance alliance, final Pose odometryPose) {
        if (odometryPose == null) {
            headingSampleCount = 0;
            return null;
        }
        final double visionHeadingDeg =
                getVisionHeadingDeg(alliance, Math.toDegrees(odometryPose.heading()));
        if (!Double.isFinite(visionHeadingDeg)) {
            headingSampleCount = 0;
            return null;
        }
        if (headingSampleCount == recentHeadings.length) {
            System.arraycopy(recentHeadings, 1, recentHeadings, 0, recentHeadings.length - 1);
            headingSampleCount--;
        }
        recentHeadings[headingSampleCount++] = visionHeadingDeg;
        final int requiredSamples =
                Math.max(1, Math.min(REORIENT_STABLE_SAMPLES, MAX_STABLE_SAMPLES));
        if (headingSampleCount < requiredSamples || !isReorientStable(requiredSamples)) {
            return null;
        }
        // Require a fresh, stable set before the next reseed.
        headingSampleCount = 0;
        return new Pose(odometryPose.x(), odometryPose.y(),
                Math.toRadians(visionHeadingDeg));
    }

    /** Drops the samples {@link #reorientedPose} has collected, e.g. when the button is released. */
    public void resetReorientSamples() {
        headingSampleCount = 0;
    }

    // ---------- Internal ----------

    /**
     * Turns the camera reading into a turret bearing comparable with the odometry one, or leaves
     * it unusable. Every early return is a reason not to trust it, never a reason to stop aiming.
     * The last reliable bearing is kept, so an active override still has something to hold.
     */
    private void updateVisionAngle(@NotNull final Alliance alliance,
                                   @NotNull final LimelightAprilTags.Cell cell) {
        visionReliable = false;
        final double actualAngleDeg = getActualAngleDegrees();
        final double yawErrorDeg = limelight.getAimYawErrorDeg(alliance, cell);
        // The settle time also has to outlast the frame age, or the angle compared with the frame
        // would be newer than the frame itself. Taking the larger of the two keeps that true when
        // either is retuned in Panels.
        final long settleMs = Math.max(TURRET_SETTLE_MS, LimelightAprilTags.MAX_RESULT_AGE_MS);
        if (!Double.isFinite(actualAngleDeg) || !Double.isFinite(yawErrorDeg)
                || sinceCommand.milliseconds() < settleMs
                || limelight.getTiltPrediction() == LimelightAprilTags.TiltPrediction.TILTING) {
            sampleCount = 0;
            return;
        }
        final double rangeIn = limelight.getAimRange(alliance) * METERS_TO_INCHES;
        if (!Double.isFinite(rangeIn) || rangeIn < MIN_RANGE_IN || rangeIn > MAX_RANGE_IN) {
            sampleCount = 0;
            return;
        }
        // The camera rides the turret, so "actual angle + yaw error" is the turret angle that
        // would centre the tag.
        addVisionSample(actualAngleDeg + yawErrorDeg + TAG_AIM_OFFSET_DEG);
        final int requiredSamples = Math.max(1, Math.min(STABLE_SAMPLES, MAX_STABLE_SAMPLES));
        if (sampleCount < requiredSamples || !isStable(requiredSamples)) {
            return;
        }
        visionAngleDeg =
                AngleUnit.normalizeDegrees(recentVisionAngles[sampleCount - 1]);
        visionReliable = true;
        sinceVisionReliable.reset();
    }

    /** Decides which bearing to command, with the hysteresis the class comment describes. */
    private void updateSource() {
        if (!VISION_OVERRIDE_ENABLED || !visionReliable) {
            // Keep an override the camera cannot confirm right now - its own command is moving the
            // turret, or a frame was missed - until the hold expires. Dropping it immediately would
            // send the turret back to the bearing the camera just contradicted, and that
            // disagreement would trigger the override again: a limit cycle instead of a correction.
            if (VISION_OVERRIDE_ENABLED && source == Source.LIMELIGHT
                    && sinceVisionReliable.milliseconds() < OVERRIDE_HOLD_MS) {
                return;
            }
            disagreementDeg = Double.NaN;
            source = Double.isFinite(odometryAngleDeg) ? Source.ODOMETRY : Source.NONE;
            return;
        }
        if (!Double.isFinite(odometryAngleDeg)) {
            // No usable pose: the camera is the only bearing left.
            disagreementDeg = Double.NaN;
            source = Source.LIMELIGHT;
            return;
        }
        disagreementDeg = AngleUnit.normalizeDegrees(visionAngleDeg - odometryAngleDeg);
        if (source == Source.LIMELIGHT) {
            if (Math.abs(disagreementDeg) > REJOIN_DEG) {
                sinceRejoinBand.reset();
                return;
            }
            if (sinceRejoinBand.milliseconds() >= REJOIN_HOLD_MS) {
                source = Source.ODOMETRY;
                sinceRejoinBand.reset();
            }
            return;
        }
        if (Math.abs(disagreementDeg) >= DISAGREE_OVERRIDE_DEG) {
            source = Source.LIMELIGHT;
            sinceRejoinBand.reset();
        } else {
            source = Source.ODOMETRY;
        }
    }

    private void commandForSource() {
        final double angleDeg = source == Source.LIMELIGHT ? visionAngleDeg : odometryAngleDeg;
        if (!Double.isFinite(angleDeg)) {
            return;
        }
        final double previousDeg = turret.getCommandedAngleDegrees();
        if (!Double.isFinite(previousDeg)) {
            // First aim command of this run: whatever the turret was doing is not this bearing.
            sinceCommand.reset();
            turret.setAngleDegrees(angleDeg);
            return;
        }
        final double stepDeg = Math.abs(AngleUnit.normalizeDegrees(angleDeg - previousDeg));
        if (stepDeg <= COMMAND_DEADBAND_DEG) {
            return;
        }
        if (stepDeg > SETTLE_STEP_DEG) {
            sinceCommand.reset();
        }
        turret.setAngleDegrees(angleDeg);
    }

    private void addVisionSample(final double angleDeg) {
        if (sampleCount == recentVisionAngles.length) {
            System.arraycopy(recentVisionAngles, 1, recentVisionAngles, 0,
                    recentVisionAngles.length - 1);
            sampleCount--;
        }
        recentVisionAngles[sampleCount++] = angleDeg;
    }

    /** True when the last {@code count} samples all lie within {@link #STABLE_SPREAD_DEG}. */
    private boolean isStable(final int count) {
        final double referenceDeg = recentVisionAngles[sampleCount - 1];
        for (int i = sampleCount - count; i < sampleCount; i++) {
            final double deltaDeg = Math.abs(
                    AngleUnit.normalizeDegrees(recentVisionAngles[i] - referenceDeg));
            if (deltaDeg > STABLE_SPREAD_DEG) {
                return false;
            }
        }
        return true;
    }

    /** True when the collected heading estimates all lie within the reorientation spread. */
    private boolean isReorientStable(final int count) {
        final double referenceDeg = recentHeadings[headingSampleCount - 1];
        for (int i = headingSampleCount - count; i < headingSampleCount; i++) {
            final double deltaDeg = Math.abs(
                    AngleUnit.normalizeDegrees(recentHeadings[i] - referenceDeg));
            if (deltaDeg > REORIENT_STABLE_SPREAD_DEG) {
                return false;
            }
        }
        return true;
    }

    private void clear(final Source next) {
        odometryAngleDeg = Double.NaN;
        visionAngleDeg = Double.NaN;
        disagreementDeg = Double.NaN;
        visionReliable = false;
        sampleCount = 0;
        source = next;
        // Home and front-lock move the turret themselves, so no frame taken now is comparable.
        sinceCommand.reset();
    }
}
