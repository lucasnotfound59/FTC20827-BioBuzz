package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.autos.Points;
import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.GamepadConfig;
import org.firstinspires.ftc.teamcode.subsystems.LimelightAprilTags;
import org.firstinspires.ftc.teamcode.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.AutoHandoff;

import java.util.Locale;

/**
 * Driver bench test for the fused turret aim: odometry bearing first, Limelight override when the
 * two disagree. Nothing here is match logic; every procedure below exists to make the failure the
 * fusion is designed for happen on purpose, so the behaviour can be seen and tuned on the robot.
 *
 * <h3>Setup</h3>
 * Put the robot 40-100 in from the HIVE with the up CELL in view, then INIT. The turret is released
 * during INIT so it can be placed by hand; START holds wherever it was left. The screen shows the
 * camera pipeline state and whether the turret feedback wire is calibrated.
 *
 * <h3>Driver procedure</h3>
 * <ol>
 * <li><b>Baseline.</b> Hold RB and leave the robot still. The turret aims at the selected CELL;
 *     after the turret settles, "Aim source" reads ODOMETRY, "Camera reliable" reads true and
 *     "Disagreement" is the tag-versus-opening offset. Note it: it is
 *     {@link TurretAim#TAG_AIM_OFFSET_DEG}. Release RB to return the turret home.</li>
 * <li><b>A/B the camera.</b> Press A to turn the Limelight override off. With a good pose nothing
 *     should change; this is the odometry-only reference for the next step.</li>
 * <li><b>Break the pose on purpose.</b> Press D-pad right: the odometry heading rotates by
 *     {@link #DEGRADE_DEG} while the camera still sees the truth. Aim again: within about a second
 *     the turret snaps onto the target and "Aim source" flips to LIMELIGHT. This is the bad INIT
 *     seed / drift case. D-pad up and down add or remove {@link #STEP_DEG} at a time; Y clears the
 *     whole injected error.</li>
 * <li><b>Drive it.</b> Drive with the sticks while aiming: the camera should keep the turret on the
 *     CELL through small pose errors, and the source should return to ODOMETRY once the views
 *     agree.</li>
 * <li><b>Reseed the heading (demo).</b> Set {@code TurretAim.DEMO_LOCALIZER_REORIENT = true} in
 *     Panels, release RB so the turret points forward, inject an error, then hold B. After a few
 *     stable frames the odometry heading is replaced by the camera heading and the injected error
 *     is gone. This needs the Limelight field map configured and the turret within
 *     {@link TurretAim#REORIENT_MAX_TURRET_DEG} of forward; if it stays "not ready", check the
 *     Limelight map and the "Field pose tags" line.</li>
 * <li><b>Off the bench.</b> The same behaviour is used by the drive TeleOps through
 *     {@code BaseDriveTeleOp.aimTurret()}; this OpMode only exposes the pieces so a driver can
 *     compare sources and force the disagreement.</li>
 * </ol>
 *
 * <h3>Controls (gamepad 1)</h3>
 * RB hold = aim; D-pad left + RB = front lock; A = Limelight override on/off; X = switch target
 * CELL; D-pad right = inject/clear the heading error; D-pad up/down = +/- fine step; Y = clear the
 * error; B hold = heading reseed demo; sticks = robot-centric drive.
 */
@Configurable
@TeleOp(name = "TEST - Turret Aim", group = "Testing")
public final class TurretAimTest extends LinearOpMode {
    // Set these in Panels before INIT. Ignored when an AUTO handoff pose is used.
    public static boolean USE_AUTO_HANDOFF = true;
    public static boolean START_ON_BLUE = false;
    public static double START_X_IN = 70.75;
    public static double START_Y_IN = 70.75;
    public static double START_HEADING_DEG = 0.0;

    // Heading error a D-pad right press injects, to imitate a bad INIT seed or accumulated drift.
    public static double DEGRADE_DEG = 12.0;
    // Fine step for D-pad up / down, in the same injected-error units.
    public static double STEP_DEG = 2.0;
    // Stick deadband for this test's robot-centric drive.
    public static double DRIVE_DEADBAND = 0.05;

    private Turret turret;
    private LimelightAprilTags limelight;
    private Localizer localizer;
    private TurretAim turretAim;
    private Drive drive;
    private GamepadConfig controls;
    private Alliance alliance;
    // Which of the alliance's two CELLs to aim at; X switches it while running.
    private boolean aimAudienceCell = true;
    // Offset added to the odometry heading: the procedure's way of making the pose wrong on purpose.
    private double injectedHeadingDeg;
    private String lastAction = "INIT";

    private boolean previousA;
    private boolean previousX;
    private boolean previousY;
    private boolean previousUp;
    private boolean previousDown;
    private boolean previousRight;

    @Override
    public void runOpMode() throws InterruptedException {
        AutoHandoff handoff = AutoHandoff.latest();
        boolean usingHandoff = USE_AUTO_HANDOFF && handoff != null;
        alliance = usingHandoff ? handoff.alliance : (START_ON_BLUE ? Alliance.BLUE : Alliance.RED);
        Pose startPose = usingHandoff ? handoff.pose
                : new Pose(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG));

        telemetry.addLine("Creating turret, Limelight and OctoQuad localizer...");
        telemetry.update();
        turret = new Turret(hardwareMap);
        limelight = new LimelightAprilTags(hardwareMap);
        // Blocks until the OctoQuad reports RUNNING. Do not construct a Follower here as well.
        localizer = new Localizer(hardwareMap);
        turretAim = new TurretAim(turret, limelight);
        drive = new Drive(hardwareMap);
        controls = new GamepadConfig(gamepad1);
        localizer.setFieldPose(startPose);

        while (opModeInInit() && !isStopRequested()) {
            // X selects BLUE, B selects RED, as in the drive TeleOps.
            if (controls.isBlueAllianceSelected() && !controls.isRedAllianceSelected()) {
                alliance = Alliance.BLUE;
            } else if (controls.isRedAllianceSelected() && !controls.isBlueAllianceSelected()) {
                alliance = Alliance.RED;
            }
            limelight.periodic();
            localizer.periodic();
            showProcedure(startPose, usingHandoff);
            sleep(50);
        }

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        // START holds the hand-placed turret, exactly like the TeleOp's preRun().
        turret.holdCurrentPosition();
        localizer.setFieldPose(startPose);
        previousA = gamepad1.a;
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        previousUp = gamepad1.dpad_up;
        previousDown = gamepad1.dpad_down;
        previousRight = gamepad1.dpad_right;

        while (opModeIsActive() && !isStopRequested()) {
            limelight.periodic();
            localizer.periodic();
            Pose pose = localizer.getFieldPose();
            handleButtons(pose);
            // handleButtons may have injected or reseeded the pose; aim with the current one.
            pose = localizer.getFieldPose();
            feedCameraGeometry(pose);

            drive.drive(deadband(-gamepad1.left_stick_y),
                    deadband(gamepad1.left_stick_x),
                    deadband(gamepad1.right_stick_x));

            if (gamepad1.right_bumper) {
                aimTurret(pose);
            } else {
                turretAim.returnHome();
            }
            showStatus(pose);
            sleep(20);
        }

        drive.stop();
        turret.release();
        gamepad1.rumble(200);
        telemetry.addLine("Test stopped; turret released.");
        telemetry.update();
    }

    // ==================== Procedures ====================

    /**
     * Aims the turret the same way the drive TeleOp does: the fused two-source aim, or the front
     * lock while D-pad left is held.
     */
    private void aimTurret(Pose pose) {
        if (pose == null) {
            return;
        }
        if (controls.isTurretLock()) {
            turretAim.lockFront();
            lastAction = "Turret locked to the robot front";
            return;
        }
        LimelightAprilTags.Cell cell = aimAudienceCell
                ? LimelightAprilTags.Cell.AUDIENCE_SIDE
                : LimelightAprilTags.Cell.JUDGE_SIDE;
        turretAim.aimAt(alliance, pose, Points.cellTarget(alliance, aimAudienceCell), cell);
    }

    /**
     * Procedure: makes the odometry pose wrong on purpose by rotating its heading, which is what a
     * bad INIT seed or slow drift does. The camera is untouched, so the two bearings disagree by
     * exactly the injected amount and the fusion has something real to correct.
     *
     * <p>The offset is added to one pose and the localizer keeps integrating from there, so it
     * persists like a real error instead of being re-applied every loop.
     */
    private void setInjectedHeadingErrorDeg(double targetDeg) {
        Pose pose = localizer.getFieldPose();
        if (pose == null) {
            return;
        }
        double deltaDeg = AngleUnit.normalizeDegrees(targetDeg - injectedHeadingDeg);
        localizer.setFieldPose(new Pose(pose.x(), pose.y(),
                pose.heading() + Math.toRadians(deltaDeg)));
        injectedHeadingDeg = AngleUnit.normalizeDegrees(targetDeg);
        lastAction = String.format(Locale.US,
                "Injected odometry heading error %.1f deg (camera unaffected)", injectedHeadingDeg);
    }

    /** Procedure: removes every injected heading error, returning the pose to its true heading. */
    private void clearInjectedHeadingError() {
        setInjectedHeadingErrorDeg(0.0);
    }

    /**
     * Procedure (demonstration): replaces the odometry heading with the one the Limelight field
     * pose implies, after {@link TurretAim#reorientedPose} decides it is stable. Only the heading
     * changes; x and y stay from the odometry, because the BIOBUZZ tags move with the HIVE.
     *
     * <p>Gated by {@link TurretAim#DEMO_LOCALIZER_REORIENT}: a wrong reseed is worse than the drift
     * it fixes, so the demonstration is opt-in.
     */
    private void tryReorientFromLimelight(Pose pose) {
        if (!TurretAim.DEMO_LOCALIZER_REORIENT) {
            lastAction = "Reseed demo off: set TurretAim.DEMO_LOCALIZER_REORIENT in Panels";
            return;
        }
        Pose correctedPose = turretAim.reorientedPose(alliance, pose);
        if (correctedPose == null) {
            lastAction = "Reseed not ready: field map, turret forward, tags and stability required";
            return;
        }
        localizer.setFieldPose(correctedPose);
        // The reseed replaces the heading, so whatever was injected is gone with it.
        injectedHeadingDeg = 0.0;
        lastAction = "Odometry heading reseeded from the Limelight field pose";
        gamepad1.rumble(120);
    }

    /** Keeps the camera's field geometry current, as the drive TeleOp does every loop. */
    private void feedCameraGeometry(Pose pose) {
        if (pose == null) {
            return;
        }
        limelight.setRobotHeadingDeg(Math.toDegrees(pose.heading()));
        limelight.setCameraYawFieldDeg(Math.toDegrees(pose.heading())
                + turretAim.getActualAngleDegrees());
    }

    // ==================== Controls ====================

    private void handleButtons(Pose pose) {
        boolean a = gamepad1.a;
        boolean x = gamepad1.x;
        boolean y = gamepad1.y;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean right = gamepad1.dpad_right;

        if (a && !previousA) {
            TurretAim.VISION_OVERRIDE_ENABLED = !TurretAim.VISION_OVERRIDE_ENABLED;
            lastAction = TurretAim.VISION_OVERRIDE_ENABLED
                    ? "Limelight override ON (fused aim)"
                    : "Limelight override OFF (odometry only)";
        }
        if (x && !previousX) {
            aimAudienceCell = !aimAudienceCell;
            lastAction = "Target CELL: "
                    + (aimAudienceCell ? "AUDIENCE_SIDE" : "JUDGE_SIDE");
        }
        if (y && !previousY) {
            clearInjectedHeadingError();
        }
        if (right && !previousRight) {
            setInjectedHeadingErrorDeg(Math.abs(injectedHeadingDeg) < 1e-6 ? DEGRADE_DEG : 0.0);
        }
        if (up && !previousUp) {
            setInjectedHeadingErrorDeg(injectedHeadingDeg + STEP_DEG);
        }
        if (down && !previousDown) {
            setInjectedHeadingErrorDeg(injectedHeadingDeg - STEP_DEG);
        }
        if (gamepad1.b) {
            tryReorientFromLimelight(pose);
        } else {
            // A held button accumulates samples; releasing it starts the estimate over.
            turretAim.resetReorientSamples();
        }

        previousA = a;
        previousX = x;
        previousY = y;
        previousUp = up;
        previousDown = down;
        previousRight = right;
    }

    // ==================== Telemetry ====================

    private void showProcedure(Pose startPose, boolean usingHandoff) {
        telemetry.addData("Alliance", alliance + "  (X = BLUE, B = RED)");
        telemetry.addData("Start pose source", usingHandoff ? "AUTO handoff" : "configured");
        telemetry.addData("Start pose", String.format(Locale.US, "(%.1f, %.1f, %.0f deg)",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading())));
        telemetry.addData("Limelight", limelight.isPipelineSynced()
                ? "AprilTag pipeline ready" : "waiting for the AprilTag pipeline");
        telemetry.addData("Field pose tags", limelight.getFieldPoseTagCount());
        turret.showPlacement(telemetry);
        telemetry.addLine();
        telemetry.addLine("RB hold: aim | D-pad left + RB: front lock | release RB: home");
        telemetry.addLine("A: Limelight override on/off | X: switch target CELL");
        telemetry.addLine("D-pad right: inject/clear " + DEGRADE_DEG + " deg heading error");
        telemetry.addLine("D-pad up/down: +/- " + STEP_DEG + " deg | Y: clear injected error");
        telemetry.addLine("B hold, turret forward: reseed odometry heading from the camera");
        telemetry.addLine();
        telemetry.addLine("Procedure: hold RB, wait for 'Camera reliable', read the disagreement,");
        telemetry.addLine("then break the pose with D-pad right and watch the source change.");
        telemetry.update();
    }

    private void showStatus(Pose pose) {
        telemetry.addData("Injected heading error (deg)", injectedHeadingDeg);
        telemetry.addData("Override enabled", TurretAim.VISION_OVERRIDE_ENABLED);
        telemetry.addData("Target CELL", aimAudienceCell ? "AUDIENCE_SIDE" : "JUDGE_SIDE");
        telemetry.addLine();
        telemetry.addData("Aim source", turretAim.getSource());
        telemetry.addData("Odometry bearing (deg)", turretAim.getOdometryAngleDeg());
        telemetry.addData("Camera bearing (deg)", turretAim.getVisionAngleDeg());
        telemetry.addData("Disagreement (deg)", turretAim.getDisagreementDeg());
        telemetry.addData("Camera reliable", turretAim.isVisionReliable());
        telemetry.addLine();
        telemetry.addData("Turret hold", turret.getHoldStatus());
        telemetry.addData("Turret command (deg)", turret.getCommandedAngleDegrees());
        telemetry.addData("Turret measured (deg)", turret.getMeasuredAngleDegrees());
        telemetry.addLine();
        telemetry.addData("Pipeline synced", limelight.isPipelineSynced());
        telemetry.addData("Result age (ms)", limelight.getResultAgeMs());
        telemetry.addData("Field pose tags", limelight.getFieldPoseTagCount());
        telemetry.addData("Our tags visible", limelight.getAllianceTagCount(alliance));
        telemetry.addData("Up CELL", limelight.getUpCell(alliance));
        telemetry.addData("Tilt", limelight.getTiltPrediction());
        double reseedHeadingDeg = pose == null ? Double.NaN
                : turretAim.getVisionHeadingDeg(alliance, Math.toDegrees(pose.heading()));
        telemetry.addData("Reseed estimate (deg)", Double.isFinite(reseedHeadingDeg)
                ? String.format(Locale.US, "%.1f", reseedHeadingDeg) : "unavailable");
        telemetry.addLine();
        if (pose != null) {
            telemetry.addData("Pose", String.format(Locale.US, "(%.1f, %.1f, %.0f deg)",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        }
        telemetry.addData("Last action", lastAction);
        telemetry.update();
    }

    // ==================== Setup helpers ====================

    private static double deadband(double input) {
        return Math.abs(input) <= DRIVE_DEADBAND ? 0.0 : input;
    }
}
