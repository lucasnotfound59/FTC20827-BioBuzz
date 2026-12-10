package org.firstinspires.ftc.teamcode.teleops;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.CheckGateAfterShot;
import org.firstinspires.ftc.teamcode.subsystems.GamepadConfig;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.LimelightAprilTags;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.utils.AutoHandoff;

/** Shared hardware, controls, and lifecycle for drive TeleOps. */
public abstract class BaseDriveTeleOp extends CommandOpMode {

    private Shooter shooter;
    private Intake intake;
    private Gate gate;
    private CheckGateAfterShot checkGate;
    private Turret turret;
    // Shared with the drive TeleOp: it aims the turret and feeds the camera its geometry.
    protected TurretAim turretAim;
    protected LimelightAprilTags limelight;
    private GamepadConfig controls;
    private boolean splitterButtonWasHeld;
    private boolean splitterDeployed;
    private AutoHandoff turretHandoff;

    @Override
    public final void initialize() {
        // An OpMode that crashed in INIT never reaches CommandOpMode's own reset and would
        // leave its subsystems registered; start from a clean scheduler.
        reset();
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        checkGate = new CheckGateAfterShot(gate, intake, shooter);
        turret = new Turret(hardwareMap);
        // The camera is bolted to the turret: it is the turret aim assist's second opinion.
        limelight = new LimelightAprilTags(hardwareMap);
        turretAim = new TurretAim(turret, limelight);
        turretHandoff = AutoHandoff.latest();
        controls = new GamepadConfig(gamepad1);
        splitterDeployed = false;
        initializeDrive(controls);
    }

    protected abstract void initializeDrive(GamepadConfig controls);

    @Override
    public final void initialize_loop() {
        updateDriveInitialization();
        if (hasTurretHandoff()) {
            telemetry.addData("Turret target from AUTO", turretHandoff.turretPosition);
        } else {
            turret.showPlacement(telemetry);
        }
        telemetry.update();
        sleep(50);
    }

    protected void updateDriveInitialization() {
        telemetry.addLine("Ready for START.");
    }

    @Override
    public final void preRun() {
        if (hasTurretHandoff()) {
            turret.hold(turretHandoff.turretPosition);
        } else {
            turret.holdCurrentPosition();
        }
        splitterButtonWasHeld = controls.isSplitterHeld();
    }

    /** AUTO left a usable turret position (it is NaN when AUTO could not read the feedback wire). */
    private boolean hasTurretHandoff() {
        return turretHandoff != null && Double.isFinite(turretHandoff.turretPosition);
    }

    @Override
    public final void run() {
        beforeDriveRun();

        // The scheduler updates the flywheel controller.
        super.run();

        boolean splitterHeld = controls.isSplitterHeld();
        if (splitterHeld && !splitterButtonWasHeld && !intake.isSplitterMoving()) {
            boolean started = splitterDeployed ? intake.retractSplitter() : intake.deploySplitter();
            if (started) {
                splitterDeployed = !splitterDeployed;
            }
        }
        splitterButtonWasHeld = splitterHeld;

        boolean fireHeld = controls.isFireHeld();
        if (controls.isSpinUpHeld() || fireHeld) {
            shooter.shoot();
            aimTurret();
        } else {
            shooter.stopFlywheel();
            // Back to the position held at START (hand placement or AUTO handoff), or the front.
            turretAim.returnHome();
        }

        // Feed only while shooting is requested and the flywheel is fast enough. Once the shot
        // ends, the gate check owns the gate, intake and preshooter until it finishes.
        boolean startCheck = !fireHeld && !checkGate.isScheduled() && gate.needsCloseCheck();
        if (startCheck) {
            schedule(checkGate);
        }
        boolean checkingGate = startCheck || checkGate.isScheduled();
        boolean gateOpen = fireHeld && !checkingGate && shooter.canOpenGate();

        if (gateOpen) {
            gate.openForFeed();

            intake.runIntakeForShooting();
            shooter.runPreshooter();
        } else if (!checkingGate) {
            if (controls.isSpinUpHeld() || fireHeld) {
                shooter.stopPreshooter();
            }
            gate.close();
            if (!fireHeld && controls.isIntakeHeld()) {
                intake.runIntake();
                shooter.preshooterForIntake();
            } else if (!fireHeld && controls.isOuttakeHeld()) {
                intake.runOuttake();
                shooter.preshooterForOuttake();
            } else {
                intake.stop();
                shooter.stopPreshooter();
            }
        }

        addDriveTelemetry();
        telemetry.addData("Shooter Left Power Actual", shooter.getLeftPower());
        telemetry.addData("Shooter Right Power Actual", shooter.getRightPower());
        telemetry.addData("Shooter Velocity Command", shooter.getCommandedVelocity());
        telemetry.addData("Shooter Left Velocity Actual", shooter.getLeftVelocity());
        telemetry.addData("Shooter Right Velocity Actual", shooter.getRightVelocity());
        telemetry.addData("Shooter Encoder Mismatch", shooter.isEncoderMismatch());
        telemetry.addData("Turret hold", turret.getHoldStatus());
        telemetry.addData("Turret angle command (deg)", turret.getCommandedAngleDegrees());
        telemetry.addData("Turret aim source", turretAim.getSource());
        telemetry.addData("Turret aim disagreement (deg)", turretAim.getDisagreementDeg());
        telemetry.addData("Turret aim vision reliable", turretAim.isVisionReliable());
        telemetry.addData("Intake Power Command", intake.getCommandedPower());
        telemetry.addData("Intake Power Actual", intake.getPower());
        telemetry.addData("Splitter rotation command", splitterDeployed ? "deploy" : "retract / initially stopped");
        telemetry.addData("Splitter timer active", intake.isSplitterMoving());
        telemetry.addData("Fire", checkingGate ? "checking gate after shot" : !fireHeld ? "-"
                : !gateOpen ? "waiting for shooter speed" : "gate open, feeding");
        telemetry.addData("Gate Position Command", gate.getPosition());
        telemetry.addData("Gate close check", gate.getCloseCheckStatus());
        telemetry.addData("Gate clear attempt", checkGate.getStatus());
        telemetry.update();
    }

    protected void beforeDriveRun() {
    }

    /** Points the turret while RB/RT is held (auto-aim, or the D-pad-left front lock). */
    protected abstract void aimTurret();

    protected abstract void stopDrive();

    protected abstract void addDriveTelemetry();

    @Override
    public final void end() {
        turret.release();
        CommandScheduler.getInstance().cancelAll();
        stopDrive();
        shooter.stop();
        intake.stop();
        intake.stopSplitter();
        gate.close();
    }
}
