package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.jetbrains.annotations.NotNull;

/** Controls the gate servo. */
@Configurable
public final class Gate extends SubsystemBase {
    // Placeholder positions in [0, 1]; tune for the mechanism in Panels.
    public static double OPEN_POSITION = 0.1;
    public static double CLOSED_POSITION = 0.4;

    private final ServoImplEx gate;

    public Gate(@NotNull final HardwareMap hMap) {
        gate = hMap.get(ServoImplEx.class, "gate");
        // The Axon MINI MK2 documents a 500 us to 2500 us range; keep the full travel.
        gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
        gate.setDirection(Servo.Direction.FORWARD);
        close();
    }

    public void open() {
        setPosition(OPEN_POSITION);
    }

    public void close() {
        setPosition(CLOSED_POSITION);
    }

    public void setPosition(double position) {
        gate.setPosition(Math.max(0.0, Math.min(1.0, position)));
    }

    /** Last commanded position, not a measurement of the servo angle. */
    public double getPosition() {
        return gate.getPosition();
    }

}
