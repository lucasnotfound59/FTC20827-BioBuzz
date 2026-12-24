package org.firstinspires.ftc.teamcode.teleops;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.autos.Points;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.GamepadConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.AutoHandoff;
import org.firstinspires.ftc.teamcode.utils.ShotSpeedCalibration;

import java.util.Locale;

/**
 * Shared Pedro driving for both TeleOps: one Pedro follower does manual drive, the B/X
 * shooting-position paths and the OctoQuad odometry. Starts from the pose where AUTO ended
 * (AutoHandoff) when there is one. Subclasses only decide how stick input becomes drive power.
 */
@Configurable
public abstract class PedroDriveTeleOp extends BaseDriveTeleOp {
    // Set these in Panels before INIT. Heading is CCW from field +x, in degrees.
    public static boolean USE_AUTO_HANDOFF = true;
    public static boolean START_ON_BLUE = false;
    public static double START_X_IN = 70.75;
    public static double START_Y_IN = 70.75;
    public static double START_HEADING_DEG = 0.0;

    // Turn on in Panels to show the raw gamepad stick axes (controller axis debugging only).
    public static boolean SHOW_RAW_STICKS = false;

    // A resets localization to the alliance's Points.RESET.
    public static boolean ENABLE_POSE_RESET = true;
    // Operator D-pad left/right: step and limit in degrees, for both the auto-aim trim and the
    // manual turret angle.
    public static double TURRET_TRIM_STEP_DEG = 5.0;
    public static double TURRET_TRIM_LIMIT_DEG = 70.0;

    // Panels offset (degrees) added to the alliance's driver-forward heading. The competition
    // direction comes from Alliance.driverForwardHeading() (RED faces +x, BLUE faces -x);
    // change this only when a practice field's driver stations face some other way.
    public static double DRIVER_FORWARD_OFFSET_DEG = 0.0;

    protected Follower follower;
    private GamepadConfig controls;
    private Alliance alliance;
    private boolean usingHandoff;
    private boolean shoot1WasHeld;
    private boolean shoot2WasHeld;
    private boolean poseResetWasHeld;
    private boolean turretModeButtonWasHeld;
    private boolean turretManual;
    // 自瞄微调角：只加在自瞄算出的角度上，修正固定偏差。切到手动再切回来时保留。
    private double turretTrimDegrees;
    // 手动模式的云台角度（0° = 车头）。每次切到手动时取云台当前指令角度，不影响自瞄微调。
    private double turretManualDegrees;
    private boolean turretTrimLeftWasHeld;
    private boolean turretTrimRightWasHeld;
    private AutoHandoff handoff;
    // Picks the alliance CELL to aim at, keeping it across the midline (see Points.CellSelector).
    private final Points.CellSelector aimSelector = new Points.CellSelector();
    // CELL selected for auto-aim; null until the first valid pose.
    private Pose aimTarget;
    // CELL a B/X distance path is shooting from; keeps the turret on it while the path runs.
    private Pose pathCell;
    private double cellDistance;

    /**
     * Sends the driver's input to the follower. forward is robot/driver-frame +x, lateral is
     * left-positive and turn is CCW-positive (Pedro's conventions), already deadbanded and scaled.
     */
    protected abstract void driveManually(double forward, double lateral, double turn);

    /** One line for the INIT screen on what stick-forward means in this TeleOp. */
    protected abstract String stickFrameHint();

    /** Live drive-frame state for telemetry; empty when the mode has no toggle (Robot-Centric). */
    protected String driveFrameState() {
        return "";
    }

    /** Returns true when manual drive should take over immediately after a mode change. */
    protected boolean updateDriveMode(GamepadConfig controls) {
        return false;
    }

    /** Field heading (degrees, CCW from field +x) that stick-forward drives along in Field-Centric. */
    protected final double driverForwardHeadingDeg() {
        return Math.toDegrees(alliance.driverForwardHeading()) + DRIVER_FORWARD_OFFSET_DEG;
    }

    /** Field-centric reference: robot heading relative to the driver-forward direction. */
    protected final double headingFromDriverForward() {
        return follower.pose().heading() - Math.toRadians(driverForwardHeadingDeg());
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
        turretManual = false;
        turretTrimDegrees = 0.0;
        turretManualDegrees = 0.0;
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
        poseResetWasHeld = controls.isPoseResetHeld();
        turretModeButtonWasHeld = controls.isTurretModeToggleHeld();
        turretTrimLeftWasHeld = controls.isTurretTrimLeftHeld();
        turretTrimRightWasHeld = controls.isTurretTrimRightHeld();
        follower.localizer.update();
        telemetry.addData("Start pose source", usingHandoff ? "AUTO handoff" : "configured");
        telemetry.addData("Alliance", alliance);
        if (usingHandoff) {
            telemetry.addData("AUTO ended at", String.format(Locale.US, "(%.1f, %.1f, %.0f deg), %.0f s ago",
                    handoff.pose.x(), handoff.pose.y(), Math.toDegrees(handoff.pose.heading()),
                    AutoHandoff.secondsSinceRecorded()));
        }
        if (!usingHandoff) {
            telemetry.addLine("Turret auto-aim starts from the configured START_* pose.");
        }
        telemetry.addLine("P2 D-pad down: toggle turret auto-aim / manual.");
        telemetry.addLine("P2 D-pad left/right: trim auto-aim, or turn the turret in manual. Right stick Y: move blocker.");
        telemetry.addLine("B/X: move to the SHOOT_1/SHOOT_2 distance from the current CELL.");
        telemetry.addLine("A: reset to the alliance RESET point when ENABLE_POSE_RESET is on.");
        telemetry.addData("B CELL distance (in)", "%.1f", shootingDistance(true));
        telemetry.addData("X CELL distance (in)", "%.1f", shootingDistance(false));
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

        boolean shoot1Held = controls.isDriveToShoot1Held();
        boolean shoot2Held = controls.isDriveToShoot2Held();
        boolean poseResetHeld = controls.isPoseResetHeld();
        Pose resetTarget = null;
        if (poseResetHeld && !poseResetWasHeld && ENABLE_POSE_RESET) {
            resetTarget = (alliance == Alliance.BLUE ? Points.Blue.RESET : Points.Red.RESET).toPose();
        }
        boolean resetPose = resetTarget != null && Double.isFinite(resetTarget.x())
                && Double.isFinite(resetTarget.y()) && Double.isFinite(resetTarget.heading());
        poseResetWasHeld = poseResetHeld;

        if (resetPose) {
            stopDrive();
            follower.setPose(resetTarget);
        } else if (!driverMoving && !driveModeChanged) {
            // Read this alliance's shared points now so Panels tuning is reflected in each new path.
            if (shoot1Held && !shoot1WasHeld) {
                followToShootingDistance(true);
            } else if (shoot2Held && !shoot2WasHeld) {
                followToShootingDistance(false);
            }
        }
        shoot1WasHeld = shoot1Held;
        shoot2WasHeld = shoot2Held;

        // FOLLOW paths and the end-of-path HOLD are left to the follower so it can settle;
        // manual power takes over on any driver input (and keeps zeroing while in MANUAL).
        if (!resetPose && (driveModeChanged || driverMoving
                || (follower.mode() != Follower.Mode.FOLLOW && follower.mode() != Follower.Mode.HOLD))) {
            driveManually(forward, lateral, turn);
        }
        follower.update();
    }

    @Override
    protected final void updateTurret(Turret turret) {
        boolean modeButtonHeld = controls.isTurretModeToggleHeld();
        if (modeButtonHeld && !turretModeButtonWasHeld) {
            turretManual = !turretManual;
            if (turretManual) {
                // 从云台当前指令角度开始，切换时云台不会跳动。还没有指令时从车头开始。
                double commanded = turret.getCommandedAngleDegrees();
                turretManualDegrees = Double.isFinite(commanded) ? commanded : 0.0;
            }
        }
        turretModeButtonWasHeld = modeButtonHeld;

        boolean trimLeftHeld = controls.isTurretTrimLeftHeld();
        boolean trimRightHeld = controls.isTurretTrimRightHeld();
        boolean trimLeft = trimLeftHeld && !turretTrimLeftWasHeld;
        boolean trimRight = trimRightHeld && !turretTrimRightWasHeld;
        turretTrimLeftWasHeld = trimLeftHeld;
        turretTrimRightWasHeld = trimRightHeld;
        double step = TURRET_TRIM_STEP_DEG;
        if (trimLeft != trimRight && Double.isFinite(step) && step > 0.0) {
            double limit = Math.max(0.0, TURRET_TRIM_LIMIT_DEG);
            double change = trimLeft ? step : -step;
            if (turretManual) {
                turretManualDegrees = Range.clip(turretManualDegrees + change, -limit, limit);
            } else {
                turretTrimDegrees = Range.clip(turretTrimDegrees + change, -limit, limit);
            }
        }

        Pose robotPose = follower.pose();
        if (follower.mode() != Follower.Mode.FOLLOW && follower.mode() != Follower.Mode.HOLD) {
            pathCell = null;
        }
        if (robotPose != null) {
            Pose selectedCell = aimSelector.select(alliance, robotPose.y());
            aimTarget = pathCell == null ? selectedCell : pathCell;
        }
        cellDistance = distanceBetween(robotPose, aimTarget);
        if (turretManual) {
            turret.setAngleDegrees(turretManualDegrees);
        } else if (robotPose != null) {
            turret.aimAt(robotPose, aimTarget, turretTrimDegrees);
        }
        // No pose yet: keep the last command.
    }

    @Override
    protected double getCellDistanceIn() {
        return ShotSpeedCalibration.distanceToCell(follower.pose(), aimTarget);
    }

    private Pose shootingTarget(boolean first) {
        if (alliance == Alliance.BLUE) {
            return (first ? Points.Blue.SHOOT_1 : Points.Blue.SHOOT_2).toPose();
        }
        return (first ? Points.Red.SHOOT_1 : Points.Red.SHOOT_2).toPose();
    }

    /** Distance from the SHOOT_1/SHOOT_2 point to the CELL it pairs with. */
    private double shootingDistance(boolean first) {
        Pose reference = shootingTarget(first);
        Pose referenceCell = Points.cellTarget(alliance, reference.y() < Alliance.FIELD_SIZE / 2);
        return distanceBetween(reference, referenceCell);
    }

    /**
     * B/X: drive to the point on the current robot-to-CELL line that is the SHOOT_1/SHOOT_2
     * distance from the CELL, so the pair keeps its calibrated distance wherever the robot is.
     */
    private void followToShootingDistance(boolean first) {
        Pose start = follower.pose();
        if (start == null || !Double.isFinite(start.x()) || !Double.isFinite(start.y())
                || !Double.isFinite(start.heading())) {
            return;
        }
        Pose cell = aimSelector.select(alliance, start.y());
        double distance = shootingDistance(first);
        double currentDistance = distanceBetween(start, cell);
        if (!Double.isFinite(distance) || distance <= 0.0 || !Double.isFinite(currentDistance)) {
            return;
        }
        if (Math.abs(currentDistance - distance) <= 0.5) {
            stopDrive();
            return;
        }

        double x = cell.x();
        double y = cell.y();
        if (currentDistance > 0.0) {
            double scale = distance / currentDistance;
            x += (start.x() - cell.x()) * scale;
            y += (start.y() - cell.y()) * scale;
        }
        if (currentDistance == 0.0 || !isOnField(x, y)) {
            // If the radial point is outside the field, try the inward horizontal radius.
            x = cell.x() + Math.copySign(distance, Alliance.FIELD_SIZE / 2 - cell.x());
            y = cell.y();
        }
        if (!isOnField(x, y)) {
            return;
        }

        Pose target = new Pose(x, y, start.heading());
        follower.follow(Paths.line(start, target)
                .heading(Interpolator.linear(start.heading(), start.heading())));
        pathCell = cell;
    }

    private static double distanceBetween(Pose a, Pose b) {
        return a == null || b == null ? Double.NaN
                : Math.hypot(b.x() - a.x(), b.y() - a.y());
    }

    private static boolean isOnField(double x, double y) {
        return x >= 0.0 && x <= Alliance.FIELD_SIZE && y >= 0.0 && y <= Alliance.FIELD_SIZE;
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
        // Subclasses with a live drive-frame toggle (Field-Centric) report the current frame,
        // the raw toggle button and a toggle counter, so a spontaneous mode flip can be
        // traced to either a real button edge or a perception/odometry issue.
        String frameState = driveFrameState();
        if (!frameState.isEmpty()) {
            telemetry.addData("Drive frame live", frameState);
        }
        // Raw stick axes only when SHOW_RAW_STICKS is switched on in Panels, so these
        // diagnostic lines do not crowd the match screen. Up on the left stick must read
        // about y=-1 and left about x=-1; +1 means the controller axes are flipped, not the robot.
        if (SHOW_RAW_STICKS) {
            telemetry.addData("Raw left stick x (left=-1)", gamepad1.left_stick_x);
            telemetry.addData("Raw left stick y (up=-1)", gamepad1.left_stick_y);
            telemetry.addData("Raw right stick x (left=-1)", gamepad1.right_stick_x);
        }
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Turret mode", turretManual ? "Manual" : "Auto-aim");
        telemetry.addData("Turret auto-aim trim (deg)", "%.1f", turretTrimDegrees);
        if (turretManual) {
            telemetry.addData("Turret manual angle (deg)", "%.1f", turretManualDegrees);
        }
        if (pose == null) {
            telemetry.addData("Distance to CELL (in)", "Unavailable");
            return;
        }
        telemetry.addData("Field x (in)", pose.x());
        telemetry.addData("Field y (in)", pose.y());
        telemetry.addData("Field heading (deg)", Math.toDegrees(pose.heading()));
        if (aimTarget != null) {
            double dx = aimTarget.x() - pose.x();
            double dy = aimTarget.y() - pose.y();
            telemetry.addData("Distance to CELL (in)", "%.1f", cellDistance);
            if (turretManual) {
                return;
            }
            // Robot-relative bearing the turret is being asked to point at; compare with the
            // physical turret and "Turret angle command (deg)" when calibrating the aim.
            double bearingDeg = AngleUnit.normalizeDegrees(
                    Math.toDegrees(Math.atan2(dy, dx) - pose.heading()) + turretTrimDegrees);
            telemetry.addData("Aim target (in)", String.format(Locale.US,
                    "(%.1f, %.1f)", aimTarget.x(), aimTarget.y()));
            telemetry.addData("Aim bearing (deg)", bearingDeg);
        }
    }
}
