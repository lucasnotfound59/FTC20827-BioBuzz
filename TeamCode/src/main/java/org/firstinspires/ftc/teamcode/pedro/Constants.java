package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drive;

/**
 * Pedro Pathing 3 follower configuration: OctoQuad localizer + mecanum drivetrain + Foresight.
 *
 * <p>Units: inches and radians. Robot axes: +x forward, +y left, heading CCW-positive. The
 * field frame the team writes poses in is documented in {@code utils/Alliance}.
 *
 * <p>Current configuration blocks are below. Verify them on this robot using the tuners
 * registered in {@code pedro/Tuning}, in the order given there, before relying on paths.
 */
public final class Constants {
    private Constants() {
    }

    /**
     * Names and directions come straight from {@code subsystems/Drive}, the wiring the
     * TeleOps already drive with. Pedro uses the same rule: positive power on every wheel
     * rolls the robot forward.
     */
    public static final MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(Drive.FRONT_LEFT_NAME);
        c.frontRightName.set(Drive.FRONT_RIGHT_NAME);
        c.backLeftName.set(Drive.BACK_LEFT_NAME);
        c.backRightName.set(Drive.BACK_RIGHT_NAME);
        c.frontLeftDirection.set(Drive.FRONT_LEFT_DIRECTION);
        c.frontRightDirection.set(Drive.FRONT_RIGHT_DIRECTION);
        c.backLeftDirection.set(Drive.BACK_LEFT_DIRECTION);
        c.backRightDirection.set(Drive.BACK_RIGHT_DIRECTION);
        c.manualBrakeMode.set(true);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.32505490806889575);
                Controller secondaryTranslationalForward = Controller.proportional(0.12009910290434789);
                Controller primaryTranslationalLateral = Controller.proportional(0.3937724421022044);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14548839556332893);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013457670370829882));
                c.brake.set(Controller.proportionalFeedforward(0.0114390198152054));

                c.headingFeedback.set(Controller.proportional(0.458232948102939));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.043390822736390576, 0.04788961138052352));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11121351883993937, 0.09864029847276828));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012060311590582342, 0.0018036369984230438));

                c.maxAchievableForwardVelocity.set(74.21438885947428);
                c.maxAchievableStrafeVelocity.set(39.81750419088152);
                c.naturalForwardDeceleration.set(42.93022225589646);
                c.naturalStrafeDeceleration.set(70.27715001639162);
            }
    );

    /**
     * Builds the follower; named {@code create} as in the Pedro 3 docs. The OctoQuad
     * localizer recalibrates its IMU and blocks until the device reports RUNNING, so call
     * this during INIT with the robot still.
     */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                createLocalizer(hardwareMap),
                createDrivetrain(hardwareMap),
                new Foresight(foresightConfig));
    }

    /**
     * Pedro writes these parameters to the OctoQuad's RAM on every INIT (not flash),
     * overriding whatever pod geometry the device had. The OctoQuad Tuner in Pedro AutoTune
     * (see pedro/Tuning) prints a replacement localizerConfig block;
     * TEST - OctoQuad shows which port each pod is on.
     */
    public static OctoQuadConfig localizerConfig = new OctoQuadConfig(c -> {
        c.name.set("octoquad");
        c.xPodPort.set(0);
        c.yPodPort.set(1);
        c.ticksPerUnit.set(505.316944406);
        c.xPodOffset.set(-4.055);
        c.yPodOffset.set(-5.118);
        c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
        c.yPodDirection.set(OctoQuad.EncoderDirection.REVERSE);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
        c.headingScalar.set(1.0);
    });

    /** The configured localizer on its own; also what pedro/Tuning hands to the tuners. */
    public static OctoQuadLocalizer createLocalizer(HardwareMap hardwareMap) {
        checkOctoQuad(hardwareMap);
        return new OctoQuadLocalizer(hardwareMap, localizerConfig);
    }

    /** The configured drivetrain on its own; also what pedro/Tuning hands to the tuners. */
    public static Mecanum createDrivetrain(HardwareMap hardwareMap) {
        return new VelocityMecanum(hardwareMap, drivetrainConfig);
    }

    /**
     * Pedro's OctoQuadLocalizer waits for RUNNING with no timeout, so a miswired or
     * IMU-less OctoQuad would hang INIT forever. Fail with a readable message instead.
     */
    private static void checkOctoQuad(HardwareMap hardwareMap) {
        OctoQuad octoQuad = hardwareMap.get(OctoQuad.class, localizerConfig.name.get());
        if (octoQuad.getChipId() != OctoQuad.OCTOQUAD_CHIP_ID) {
            throw new IllegalStateException("OctoQuad chip ID mismatch: check the I2C wiring"
                    + " and that the device is configured as OctoQuadFTC.");
        }
        if (octoQuad.getLocalizerStatus() == OctoQuad.LocalizerStatus.FAULT_NO_IMU) {
            throw new IllegalStateException("OctoQuad reports no IMU: Pedro's OctoQuad"
                    + " localizer needs an OctoQuad MK2.");
        }
    }
}
