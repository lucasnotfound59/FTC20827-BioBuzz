package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

@Configurable
@TeleOp(name = "TEST - Motor", group = "Testing")
public final class MotorTest extends OpMode {
    public static String MOTOR_NAME = "motor1"; // Read during INIT.
    public static boolean ENABLED = false;
    public static boolean USE_VELOCITY = false;
    public static double POWER = 0.0;
    public static double VELOCITY_TICKS_PER_SECOND = 0.0;

    private DcMotorEx motor;
    private boolean velocityMode;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        ENABLED = false;
        motor.setPower(0.0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        velocityMode = false;
        telemetry.addData("Motor", MOTOR_NAME);
        telemetry.addLine("Set mode, target and ENABLED in Panels Configurables.");
    }

    @Override
    public void loop() {
        boolean requestedVelocityMode = USE_VELOCITY;
        if (requestedVelocityMode != velocityMode) {
            motor.setPower(0.0);
            motor.setMode(requestedVelocityMode ? DcMotor.RunMode.RUN_USING_ENCODER
                    : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            velocityMode = requestedVelocityMode;
        }

        boolean enabled = ENABLED;
        if (velocityMode) {
            double targetVelocity = enabled ? VELOCITY_TICKS_PER_SECOND : 0.0;
            motor.setVelocity(targetVelocity);
            telemetry.addData("Target velocity (ticks/s)", "%.1f", targetVelocity);
        } else {
            double targetPower = enabled ? Range.clip(POWER, -1.0, 1.0) : 0.0;
            motor.setPower(targetPower);
            telemetry.addData("Target power", "%.2f", targetPower);
        }
        telemetry.addData("Enabled", enabled);
        telemetry.addData("Mode", velocityMode ? "setVelocity" : "setPower");
        telemetry.addData("Measured velocity (ticks/s)", "%.1f", motor.getVelocity());
        telemetry.addData("Encoder position (ticks)", motor.getCurrentPosition());
    }

    @Override
    public void stop() {
        ENABLED = false;
        motor.setPower(0.0);
    }
}
