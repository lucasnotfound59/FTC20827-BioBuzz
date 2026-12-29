package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.GamepadConfig;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.ButtonEdge;

/**
 * Field-centric manual drive: stick-forward drives along the alliance's driver-forward
 * heading ({@link Alliance#driverForwardHeading()} plus
 * {@link PedroDriveTeleOp#DRIVER_FORWARD_OFFSET_DEG}). Pose, B/X paths and AUTO handoff come
 * from {@link PedroDriveTeleOp}.
 */
@TeleOp(name = "Field-Centric")
public final class FieldCentricDrive extends PedroDriveTeleOp {
    private boolean robotCentric;
    private final ButtonEdge driveModeButton = new ButtonEdge();
    private int modeToggleCount;

    @Override
    protected boolean updateDriveMode(GamepadConfig controls) {
        if (!driveModeButton.pressed(controls.isDriveModeToggleHeld())) {
            return false;
        }
        robotCentric = !robotCentric;
        modeToggleCount++;
        controls.rumble(200);
        return true;
    }

    @Override
    protected String driveFrameState() {
        return (robotCentric ? "ROBOT (headless)" : "FIELD (driver-forward)")
                + ", p2 dpad_up=" + gamepad2.dpad_up + ", toggles=" + modeToggleCount;
    }

    @Override
    protected void driveManually(double forward, double lateral, double turn) {
        if (robotCentric) {
            follower.manual(forward, lateral, turn);
        } else {
            follower.manual(ManualDrive.fieldCentric(forward, lateral, turn,
                    headingFromDriverForward()));
        }
    }

    @Override
    protected String stickFrameHint() {
        return (robotCentric ? "ROBOT: forward follows the robot."
                : "FIELD: forward = driver-forward (" + Math.round(driverForwardHeadingDeg()) + " deg).")
                + " P2 D-pad up: toggle drive frame and cancel the current path.";
    }
}
