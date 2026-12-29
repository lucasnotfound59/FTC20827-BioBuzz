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
import org.firstinspires.ftc.teamcode.utils.ButtonEdge;
import org.firstinspires.ftc.teamcode.utils.ShotSpeedCalibration;
import org.firstinspires.ftc.teamcode.utils.StopActions;

/** Shared hardware, controls, and lifecycle for drive TeleOps. */
public abstract class BaseDriveTeleOp extends CommandOpMode {

    private enum FireState {
        IDLE("-"),
        OUT_OF_RANGE("CELL outside turret range - turn the robot"),
        SPINNING_UP("waiting for shooter speed"),
        FEEDING("gate open, feeding");

        final String message;

        FireState(String message) {
            this.message = message;
        }
    }

    private Shooter shooter;
    private Intake intake;
    private Gate gate;
    private Turret turret;
    private Blocker blocker;
    protected GamepadConfig controls;
    private final ButtonEdge splitterButton = new ButtonEdge();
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
        splitterButton.pressed(controls.isSplitterHeld());
        blocker.deploy();
        if (Shooter.TELEOP_ALWAYS_ON) {
            shooter.runAtFixedShootVelocity();
        }
    }

    @Override
    public final void run() {
        beforeDriveRun();

        boolean spinUpHeld = controls.isSpinUpHeld();
        boolean fireHeld = controls.isFireHeld();
        boolean shooterAlwaysOn = Shooter.TELEOP_ALWAYS_ON;
        if (shooterAlwaysOn) {
            shooter.runAtFixedShootVelocity();
        } else if (spinUpHeld || fireHeld) {
            shooter.setVelocity(ShotSpeedCalibration.targetVelocity(getCellDistanceIn()));
        }

        // The scheduler updates the flywheel controller.
        super.run();
        blocker.moveManually(controls.getBlockerAdjustment());

        updateSplitter();
        if (!shooterAlwaysOn && !spinUpHeld && !fireHeld) {
            shooter.stopFlywheel();
        }
        updateTurret(turret);

        FireState fire = fireState(fireHeld);
        updateFeed(fire, spinUpHeld);
        addDriveTelemetry();
        addMechanismTelemetry(shooterAlwaysOn, fire);
        telemetry.update();
    }

    private void updateSplitter() {
        if (!splitterButton.pressed(controls.isSplitterHeld())) {
            return;
        }
        boolean commanded = splitterDeployed ? intake.retractSplitter() : intake.deploySplitter();
        if (commanded) {
            splitterDeployed = !splitterDeployed;
        }
    }

    private FireState fireState(boolean fireHeld) {
        if (!fireHeld) {
            return FireState.IDLE;
        }
        if (turret.isTargetOutOfRange()) {
            return FireState.OUT_OF_RANGE;
        }
        return shooter.canOpenGate() ? FireState.FEEDING : FireState.SPINNING_UP;
    }

    private void updateFeed(FireState fire, boolean spinUpHeld) {
        if (fire == FireState.FEEDING) {
            gate.open();
            intake.runIntakeForShooting();
            shooter.runPreshooter();
            return;
        }

        // RT blocks collection and ejection while waiting. LB overrides LT, RB holds the load.
        boolean collecting = fire == FireState.IDLE && controls.isIntakeHeld();
        boolean ejecting = fire == FireState.IDLE && !collecting && controls.isOuttakeHeld();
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

    private void addMechanismTelemetry(boolean shooterAlwaysOn, FireState fire) {
        telemetry.addData("Shooter", shooter.isAvailable() ? "ready" : "no hardware - shooting disabled");
        telemetry.addData("Shooter activation", shooterAlwaysOn ? "Always on" : "R1 / R2");
        telemetry.addData("Shooter Distance Mode", ShotSpeedCalibration.status(getCellDistanceIn()));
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
        telemetry.addData("Fire", fire.message);
        telemetry.addData("Gate Position Command", gate.getPosition());
    }

    protected void beforeDriveRun() {
    }

    /** Updates the turret every TeleOp loop in the selected mode. */
    protected abstract void updateTurret(Turret turret);

    /** Robot-to-aimed-CELL distance in inches for distance-based flywheel speed; NaN keeps SHOOT_VELOCITY. */
    protected double getCellDistanceIn() {
        return Double.NaN;
    }

    protected abstract void stopDrive();

    protected abstract void addDriveTelemetry();

    @Override
    public final void end() {
        StopActions.runAll(
                turret::release,
                () -> CommandScheduler.getInstance().cancelAll(),
                this::stopDrive,
                shooter::stop,
                intake::stop,
                intake::retractSplitter,
                gate::close);
    }
}
