package org.firstinspires.ftc.teamcode.teleops;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.GamepadConfig;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.ShotSpeedCalibration;

/** Shared hardware, controls, and lifecycle for drive TeleOps. */
public abstract class BaseDriveTeleOp extends CommandOpMode {

    private Shooter shooter;
    private Intake intake;
    private Gate gate;
    private Turret turret;
    private Blocker blocker;
    private GamepadConfig controls;
    private boolean splitterButtonWasHeld;
    private boolean splitterDeployed;

    @Override
    public final void initialize() {
        // An OpMode that crashed in INIT never reaches CommandOpMode's own reset and would
        // leave its subsystems registered; start from a clean scheduler.
        reset();
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        turret = new Turret(hardwareMap);
        blocker = new Blocker(hardwareMap);
        controls = new GamepadConfig(gamepad1, gamepad2);
        splitterDeployed = false;
        initializeDrive(controls);
    }

    protected abstract void initializeDrive(GamepadConfig controls);

    @Override
    public final void initialize_loop() {
        updateDriveInitialization();
        telemetry.update();
        sleep(50);
    }

    protected void updateDriveInitialization() {
        telemetry.addLine("Ready for START.");
    }

    @Override
    public final void preRun() {
        splitterButtonWasHeld = controls.isSplitterHeld();
        blocker.deploy();
        if (Shooter.TELEOP_ALWAYS_ON) {
            shooter.runAtFixedShootVelocity();
        }
    }

    @Override
    public final void run() {
        beforeDriveRun();

        boolean fireHeld = controls.isFireHeld();
        boolean spinUpHeld = controls.isSpinUpHeld();
        boolean shooterAlwaysOn = Shooter.TELEOP_ALWAYS_ON;
        updateTurret(turret);
        if (shooterAlwaysOn) {
            shooter.runAtFixedShootVelocity();
        } else if (spinUpHeld || fireHeld) {
            shooter.shoot(ShotSpeedCalibration.targetVelocity(distanceToCell()));
        } else if (shooter.isFlywheelRequested()) {
            shooter.stopFlywheel();
        }

        // The scheduler updates the flywheel controller.
        super.run();
        blocker.moveManually(controls.getBlockerAdjustment());

        boolean splitterHeld = controls.isSplitterHeld();
        if (splitterHeld && !splitterButtonWasHeld) {
            boolean commanded = splitterDeployed ? intake.retractSplitter() : intake.deploySplitter();
            if (commanded) {
                splitterDeployed = !splitterDeployed;
            }
        }
        splitterButtonWasHeld = splitterHeld;

        // Open the gate only while shooting is requested and the flywheel is fast enough.
        boolean gateOpen = fireHeld && shooter.canOpenGate();
        boolean collecting = !fireHeld && controls.isIntakeHeld();
        boolean ejecting = !fireHeld && !collecting && controls.isOuttakeHeld();

        if (gateOpen) {
            gate.open();
            intake.runIntakeForShooting();
            shooter.runPreshooter();
        } else {
            gate.close();
            if (ejecting) {
                intake.runOuttake();
                shooter.preshooterForOuttake();
            } else if (spinUpHeld) {
                intake.runIntakeSlow();
                shooter.runPreshooterSlow();
            } else if (collecting) {
                intake.runIntake();
                shooter.preshooterForIntake();
            } else {
                intake.stop();
                shooter.stopPreshooter();
            }
        }

        addDriveTelemetry();
        telemetry.addData("Shooter activation", shooterAlwaysOn ? "Always on" : "R1 / R2");
        telemetry.addData("Shooter", shooter.isAvailable() ? "ready" : "no hardware - shooting disabled");
        telemetry.addData("Shooter Left Power Actual", shooter.getLeftPower());
        telemetry.addData("Shooter Right Power Actual", shooter.getRightPower());
        telemetry.addData("Shooter Velocity Command", shooter.getCommandedVelocity());
        telemetry.addData("Shooter Left Velocity Actual", shooter.getLeftVelocity());
        telemetry.addData("Shooter Right Velocity Actual", shooter.getRightVelocity());
        telemetry.addData("Shooter Encoder Mismatch", shooter.isEncoderMismatch());
        telemetry.addData("Turret angle command (deg)", turret.getCommandedAngleDegrees());
        telemetry.addData("Turret servo command", turret.getCommandedPosition());
        telemetry.addData("Intake", intake.isAvailable() ? "ready" : "no hardware - intake disabled");
        telemetry.addData("Intake Power Command", intake.getCommandedPower());
        telemetry.addData("Intake Power Actual", intake.getPower());
        telemetry.addData("Splitter Position Command", intake.getSplitterPosition());
        telemetry.addData("Blocker Position Command", blocker.getCommandedPosition());
        telemetry.addData("Fire", !fireHeld ? "-"
                : !gateOpen ? "waiting for shooter speed" : "gate open, feeding");
        telemetry.addData("Gate Position Command", gate.getPosition());
        telemetry.update();
    }

    protected void beforeDriveRun() {
    }

    /** Updates the turret every TeleOp loop in the selected mode. */
    protected abstract void updateTurret(Turret turret);

    protected abstract double distanceToCell();

    protected abstract void stopDrive();

    protected abstract void addDriveTelemetry();

    @Override
    public final void end() {
        turret.release();
        CommandScheduler.getInstance().cancelAll();
        stopDrive();
        shooter.stop();
        intake.stop();
        intake.retractSplitter();
        gate.close();
    }
}
