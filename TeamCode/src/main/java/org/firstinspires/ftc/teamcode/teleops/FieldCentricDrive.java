package org.firstinspires.ftc.teamcode.teleops;

import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.GamepadConfig;

/**
 * Field-centric manual drive: stick-forward drives along
 * {@link PedroDriveTeleOp#DRIVER_FORWARD_HEADING_DEG}, the one field direction both alliances'
 * drivers face. Pose, B/X paths and AUTO handoff come from {@link PedroDriveTeleOp}.
 */
@TeleOp(name = "Field-Centric")
public final class FieldCentricDrive extends PedroDriveTeleOp {
    private boolean robotCentric;
    private boolean driveModeWasHeld;
    private int modeToggleCount;

    @Override
    protected boolean updateDriveMode(GamepadConfig controls) {
        boolean held = controls.isDriveModeToggleHeld();
        boolean changed = held && !driveModeWasHeld;
        driveModeWasHeld = held;
        if (changed) {
            robotCentric = !robotCentric;
            modeToggleCount++;
            controls.rumble(200);
        }
        return changed;
    }

    @Override
    protected String driveFrameState() {
        return (robotCentric ? "ROBOT (headless)" : "FIELD (driver-forward)")
                + ", dpad_right=" + gamepad1.dpad_right + ", toggles=" + modeToggleCount;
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
                : "FIELD: forward = driver-forward (" + Math.round(DRIVER_FORWARD_HEADING_DEG) + " deg).")
                + " D-pad right: toggle drive frame and cancel the current path.";
    }
}
