package org.firstinspires.ftc.teamcode.teleops;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.autos.Points;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.GamepadConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.AutoHandoff;

import java.util.Locale;

/**
 * Shared Pedro driving for both TeleOps: one Pedro follower does manual drive, the B/X
 * shooting-position paths and the OctoQuad odometry. Starts from the pose where AUTO ended
 * (AutoHandoff) when there is one; gamepad 1 Y resets the odometry to the alliance's
 * reset pose. Subclasses only decide how stick input becomes drive power.
 */
@Configurable
public abstract class PedroDriveTeleOp extends BaseDriveTeleOp {
    // Set these in Panels before INIT. Heading is CCW from field +x, in degrees.
    public static boolean USE_AUTO_HANDOFF = true;
    public static boolean START_ON_BLUE = false;
    public static double START_X_IN = 70.75;
    public static double START_Y_IN = 70.75;
    public static double START_HEADING_DEG = 0.0;

    // Gamepad 1 Y resets the odometry to this pose for the current alliance, e.g. with the
    // robot pushed against a known spot. Field frame, inches and degrees.
    // TODO: placeholders, fill in the measured reset poses. Y is ignored until then.
    public static double RED_RESET_X_IN = 0.0;
    public static double RED_RESET_Y_IN = 0.0;
    public static double RED_RESET_HEADING_DEG = 0.0;
    public static double BLUE_RESET_X_IN = 0.0;
    public static double BLUE_RESET_Y_IN = 0.0;
    public static double BLUE_RESET_HEADING_DEG = 0.0;

    // Turn on in Panels to show the raw gamepad stick axes (controller axis debugging only).
    public static boolean SHOW_RAW_STICKS = false;

    protected Follower follower;
    private GamepadConfig controls;
    private Alliance alliance;
    private boolean usingHandoff;
    private boolean shoot1WasHeld;
    private boolean shoot2WasHeld;
    private boolean resetWasHeld;
    private AutoHandoff handoff;
    // Picks the alliance CELL to aim at, keeping it across the midline (see Points.CellSelector).
    private final Points.CellSelector aimSelector = new Points.CellSelector();
    // CELL the turret is currently aiming at; null until the first valid pose.
    private Pose aimTarget;

    /**
     * Sends the driver's input to the follower. forward is robot/driver-frame +x, lateral is
     * left-positive and turn is CCW-positive (Pedro's conventions), already deadbanded and scaled.
     */
    protected abstract void driveManually(double forward, double lateral, double turn);

    /** One line for the INIT screen on what stick-forward means in this TeleOp. */
    protected abstract String stickFrameHint();

    /** Returns true when manual drive should take over immediately after a mode change. */
    protected boolean updateDriveMode(GamepadConfig controls) {
        return false;
    }

    /** AUTO uses the alliance driver frame; standalone driving uses heading zero as forward. */
    protected final double headingFromDriverForward() {
        return follower.pose().heading() - (usingHandoff ? alliance.driverForwardHeading() : 0.0);
    }

    protected final boolean isUsingAutoHandoff() {
        return usingHandoff;
    }

    @Override
    protected final void initializeDrive(GamepadConfig controls) {
        this.controls = controls;
        handoff = AutoHandoff.latest();
        usingHandoff = USE_AUTO_HANDOFF && handoff != null;
        alliance = usingHandoff ? handoff.alliance : (START_ON_BLUE ? Alliance.BLUE : Alliance.RED);
        Pose startPose = usingHandoff ? handoff.pose
                : new Pose(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG));

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        // Hold the end pose after a B/X path so the robot settles on the shooting point
        // instead of freezing mid-turn (path completion is position-based, the heading may
        // still be converging). Stick input still takes over immediately via driverMoving.
        follower.holdEnd.set(true);
    }

    @Override
    protected final void updateDriveInitialization() {
        if (!usingHandoff) {
            if (controls.isBlueAllianceSelected() && !controls.isRedAllianceSelected()) {
                START_ON_BLUE = true;
            } else if (controls.isRedAllianceSelected() && !controls.isBlueAllianceSelected()) {
                START_ON_BLUE = false;
            }
            alliance = START_ON_BLUE ? Alliance.BLUE : Alliance.RED;
            telemetry.addLine("INIT alliance: X = BLUE, B = RED (or set START_ON_BLUE in Panels).");
        }
        // Selecting an alliance during INIT must not launch a shooting path at START.
        shoot1WasHeld = controls.isDriveToShoot1Held();
        shoot2WasHeld = controls.isDriveToShoot2Held();
        follower.localizer.update();
        telemetry.addData("Start pose source", usingHandoff ? "AUTO handoff" : "configured");
        telemetry.addData("Alliance", alliance);
        if (usingHandoff) {
            telemetry.addData("AUTO ended at", String.format(Locale.US, "(%.1f, %.1f, %.0f deg), %.0f s ago",
                    handoff.pose.x(), handoff.pose.y(), Math.toDegrees(handoff.pose.heading()),
                    AutoHandoff.secondsSinceRecorded()));
        }
        telemetry.addLine(isResetPoseConfigured()
                ? "Y: reset odometry to the " + alliance + " reset pose."
                : "Y reset disabled: fill in the " + alliance + " RESET_* poses (still 0,0,0 placeholders).");
        if (isPoseUnreferenced()) {
            telemetry.addLine("WARNING: no AUTO handoff and no Y reset pose - turret auto-aim uses the "
                    + "START_* guess. Hold D-pad left to lock the turret to the front.");
        }
        telemetry.addLine("D-pad left (hold): lock turret to the robot front instead of auto-aim.");
        telemetry.addLine("B: shoot1. X: shoot2. Move a drive stick to cancel.");
        telemetry.addData("B shooting target", shootingTarget(true));
        telemetry.addData("X shooting target", shootingTarget(false));
        telemetry.addLine(stickFrameHint());
    }

    @Override
    protected final void beforeDriveRun() {
        boolean driveModeChanged = updateDriveMode(controls);
        double forward = applyDeadband(controls.getForward()) * GamepadConfig.DRIVE_LIMIT;
        // Pedro uses left-positive strafe and CCW-positive turn.
        double lateral = -applyDeadband(controls.getStrafe()) * GamepadConfig.DRIVE_LIMIT;
        double turn = -applyDeadband(controls.getTurn()) * GamepadConfig.TURN_LIMIT;
        boolean driverMoving = forward != 0 || lateral != 0 || turn != 0;
        boolean resetHeld = controls.isResetPoseHeld();
        if (resetHeld && !resetWasHeld && isResetPoseConfigured()) {
            resetPose();
        }
        resetWasHeld = resetHeld;

        boolean shoot1Held = controls.isDriveToShoot1Held();
        boolean shoot2Held = controls.isDriveToShoot2Held();

        if (!driverMoving && !driveModeChanged) {
            // Read this alliance's shared points now so Panels tuning is reflected in each new path.
            if (shoot1Held && !shoot1WasHeld) {
                followTo(shootingTarget(true));
            } else if (shoot2Held && !shoot2WasHeld) {
                followTo(shootingTarget(false));
            }
        }
        shoot1WasHeld = shoot1Held;
        shoot2WasHeld = shoot2Held;

        // FOLLOW paths and the end-of-path HOLD are left to the follower so it can settle;
        // manual power takes over on any driver input (and keeps zeroing while in MANUAL).
        if (driveModeChanged || driverMoving
                || (follower.mode() != Follower.Mode.FOLLOW && follower.mode() != Follower.Mode.HOLD)) {
            driveManually(forward, lateral, turn);
        }
        follower.update();
    }

    @Override
    protected final void aimTurret(Turret turret) {
        // Manual override first: auto-aim is only as good as the odometry pose, and a standalone
        // TeleOp starts from the configured START_* pose wherever the robot really is. While
        // D-pad left is held the turret ignores the pose and points at the robot front.
        if (controls.isTurretLockHeld()) {
            turret.lockTurret();
            return;
        }
        Pose robotPose = follower.pose();
        if (robotPose != null) {
            aimTarget = aimSelector.select(alliance, robotPose.y());
            turret.aimAt(robotPose, aimTarget);
        }
        // No pose yet: keep the last command.
    }

    /**
     * True when the odometry has no trustworthy reference: no AUTO handoff and no measured Y
     * reset pose, so the pose (and therefore the turret aim) is just the configured START_*
     * guess. Shown on the Driver Station so the drivers know to use the D-pad-left lock.
     */
    private boolean isPoseUnreferenced() {
        return !usingHandoff && !isResetPoseConfigured();
    }

    private Pose shootingTarget(boolean first) {
        if (alliance == Alliance.BLUE) {
            return (first ? Points.Blue.SHOOT_1 : Points.Blue.SHOOT_2).toPose();
        }
        return (first ? Points.Red.SHOOT_1 : Points.Red.SHOOT_2).toPose();
    }

    private void followTo(Pose target) {
        Pose start = follower.pose();
        follower.follow(Paths.line(start, target)
                .heading(Interpolator.linear(start.heading(), target.heading())));
    }

    /** The configured reset pose for the current alliance. */
    private Pose allianceResetPose() {
        return alliance == Alliance.BLUE
                ? new Pose(BLUE_RESET_X_IN, BLUE_RESET_Y_IN, Math.toRadians(BLUE_RESET_HEADING_DEG))
                : new Pose(RED_RESET_X_IN, RED_RESET_Y_IN, Math.toRadians(RED_RESET_HEADING_DEG));
    }

    /** True once the alliance's reset pose is measured; the all-zero TODO placeholder is not a usable pose. */
    private boolean isResetPoseConfigured() {
        Pose reset = allianceResetPose();
        return reset.x() != 0.0 || reset.y() != 0.0 || reset.heading() != 0.0;
    }

    /**
     * Overwrites the odometry (OctoQuad) pose with the alliance's reset pose, drops any B/X path
     * or end-of-path hold that was running (it was planned from the old pose) and rumbles
     * gamepad 1 to confirm.
     */
    private void resetPose() {
        follower.setPose(allianceResetPose());
        follower.manual(0, 0, 0);
        controls.rumble(200);
    }

    private double applyDeadband(double input) {
        double deadband = GamepadConfig.DRIVE_DEADBAND;
        if (Math.abs(input) <= deadband) {
            return 0;
        }
        return Math.copySign((Math.abs(input) - deadband) / (1 - deadband), input);
    }

    @Override
    protected final void stopDrive() {
        follower.stop();
        follower.drivetrain.stop();
    }

    @Override
    protected final void addDriveTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Pedro", follower.mode());
        telemetry.addData("Drive frame", stickFrameHint());
        // Raw stick axes only when SHOW_RAW_STICKS is switched on in Panels, so these
        // diagnostic lines do not crowd the match screen. Up on the left stick must read
        // about y=-1 and left about x=-1; +1 means the controller axes are flipped, not the robot.
        if (SHOW_RAW_STICKS) {
            telemetry.addData("Raw left stick x (left=-1)", gamepad1.left_stick_x);
            telemetry.addData("Raw left stick y (up=-1)", gamepad1.left_stick_y);
            telemetry.addData("Raw right stick x (left=-1)", gamepad1.right_stick_x);
        }
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Turret", controls.isTurretLockHeld() ? "locked to front (D-pad left)"
                : isPoseUnreferenced() ? "auto-aim from START_* guess - check it" : "auto-aim");
        Pose reset = allianceResetPose();
        telemetry.addData("Y reset pose", String.format(Locale.US, "(%.1f, %.1f, %.0f deg)",
                reset.x(), reset.y(), Math.toDegrees(reset.heading())));
        telemetry.addData("Field x (in)", pose.x());
        telemetry.addData("Field y (in)", pose.y());
        telemetry.addData("Field heading (deg)", Math.toDegrees(pose.heading()));
        if (aimTarget != null) {
            double dx = aimTarget.x() - pose.x();
            double dy = aimTarget.y() - pose.y();
            // Robot-relative bearing the turret is being asked to point at; compare with the
            // physical turret and "Turret angle command (deg)" when calibrating the aim.
            double bearingDeg = AngleUnit.normalizeDegrees(
                    Math.toDegrees(Math.atan2(dy, dx) - pose.heading()));
            telemetry.addData("Aim target (in)", String.format(Locale.US,
                    "(%.1f, %.1f)", aimTarget.x(), aimTarget.y()));
            telemetry.addData("Aim distance (in)", Math.hypot(dx, dy));
            telemetry.addData("Aim bearing (deg)", bearingDeg);
        }
    }
}
