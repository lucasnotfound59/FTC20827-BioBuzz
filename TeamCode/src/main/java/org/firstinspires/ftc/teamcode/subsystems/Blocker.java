package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

/** Position servo that deploys the blocker at TeleOp START. */
@Configurable
public final class Blocker extends SubsystemBase {
    public static double INIT_POSITION = 0.5;
    public static double DEPLOY_POSITION = 0.5;
    public static double MANUAL_POSITION_PER_SECOND = 0.5;
    private static final double STICK_DEADBAND = 0.05;

    private final Servo servo;
    private final ElapsedTime manualTimer = new ElapsedTime();
    private double commandedPosition = Double.NaN;

    public Blocker(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, "blocker");
        if (servo != null) {
            servo.setDirection(Servo.Direction.FORWARD);
            setPosition(INIT_POSITION);
        }
    }

    public void deploy() {
        setPosition(DEPLOY_POSITION);
        manualTimer.reset();
    }

    /** Positive input increases logical position. Centering the stick holds the last position. */
    public void moveManually(double input) {
        double elapsed = Math.min(manualTimer.seconds(), 0.1);
        manualTimer.reset();
        if (Math.abs(input) > STICK_DEADBAND) {
            setPosition(commandedPosition + input * MANUAL_POSITION_PER_SECOND * elapsed);
        }
    }

    private void setPosition(double position) {
        if (servo != null && Double.isFinite(position)) {
            commandedPosition = Math.max(0.0, Math.min(1.0, position));
            servo.setPosition(commandedPosition);
        }
    }

    public double getCommandedPosition() {
        return commandedPosition;
    }
}
