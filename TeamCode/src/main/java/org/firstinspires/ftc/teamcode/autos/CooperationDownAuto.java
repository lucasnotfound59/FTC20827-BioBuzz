package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.autos.Points.Blue;
import org.firstinspires.ftc.teamcode.autos.Points.Red;
import org.firstinspires.ftc.teamcode.utils.Alliance;

/** Shoot at SHOOT_1, collect the GARDEN and FLOWER_1 in turn, returning to SHOOT_1 after each. */
abstract class CooperationDownAuto extends BaseAuto {
    CooperationDownAuto(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected final Pose startPose() {
        return alliancePose(Red.START, Blue.START);
    }

    protected final Command buildCooperationDown(double shootSeconds, double flowerSeconds,
            double gardenSeconds, double waitAfterGardenSeconds, long extendedTimeoutMs,
            double parkReserveSeconds) {
        Pose start = startPose();
        Pose shoot1 = alliancePose(Red.SHOOT_1, Blue.SHOOT_1);
        Pose flowerPrep1 = alliancePose(Red.FLOWER_PREP_1, Blue.FLOWER_PREP_1);
        Pose flower1 = alliancePose(Red.FLOWER_1, Blue.FLOWER_1);
        Pose gardenPrep = alliancePose(Red.GARDEN_PREP, Blue.GARDEN_PREP);
        Pose garden = alliancePose(Red.GARDEN, Blue.GARDEN);
        Pose park = alliancePose(Red.STOP_1, Blue.STOP_1);

        Path startToShoot1 = line(start, shoot1);
        Path shoot1ToFlowerPrep1 = curve(shoot1,
                alliancePose(Red.SHOOT_1_TO_FLOWER_PREP_1_CTRL, Blue.SHOOT_1_TO_FLOWER_PREP_1_CTRL), flowerPrep1,
                Interpolator.linear(shoot1.heading(), flowerPrep1.heading()));
        Path flowerPrep1ToFlower1 = line(flowerPrep1, flower1,
                Interpolator.constant(flower1.heading()));
        Path flower1ToShoot1 = curve(flower1,
                alliancePose(Red.FLOWER_1_TO_SHOOT_1_CTRL, Blue.FLOWER_1_TO_SHOOT_1_CTRL), shoot1,
                Interpolator.linear(flower1.heading(), shoot1.heading()));
        Path shoot1ToGardenPrep = curve(shoot1,
                alliancePose(Red.SHOOT_1_TO_GARDEN_PREP_CTRL, Blue.SHOOT_1_TO_GARDEN_PREP_CTRL), gardenPrep,
                Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(shoot1.heading(), gardenPrep.heading()))
                        .until(1.0, Interpolator.constant(gardenPrep.heading())));
        Path gardenPrepToGarden = line(gardenPrep, garden,
                Interpolator.constant(garden.heading()));
        Path gardenToShoot1 = line(garden, shoot1,
                Interpolator.piecewise()
                        .until(0.5, Interpolator.constant(garden.heading()))
                        .until(1.0, Interpolator.linear(garden.heading(), shoot1.heading())));
        Path shoot1ToStop1 = curve(shoot1,
                alliancePose(Red.SHOOT_1_TO_STOP_1_CTRL, Blue.SHOOT_1_TO_STOP_1_CTRL), park,
                Interpolator.piecewise()
                        .until(0.7, Interpolator.constant(shoot1.heading()))
                        .until(1.0, Interpolator.linear(shoot1.heading(), park.heading())));

        Command scoring = new SequentialCommandGroup(
                intakeSlow(),
                spinUp(),
                new SequentialCommandGroup(
                        follow(startToShoot1),
                        settleAt(shoot1),
                        shoot(shootSeconds)),
                follow(shoot1ToGardenPrep),
                intakeOn(),
                follow(gardenPrepToGarden),
                waitSeconds(gardenSeconds),
                intakeSlow(),
                spinUp(),
                new SequentialCommandGroup(
                        follow(gardenToShoot1, PATH_SPEED_FRACTION, extendedTimeoutMs),
                        settleAt(shoot1),
                        waitSeconds(waitAfterGardenSeconds),
                        shoot(shootSeconds)),
                deploySplitter(),
                follow(shoot1ToFlowerPrep1),
                intakeOn(),
                follow(flowerPrep1ToFlower1),
                waitSeconds(flowerSeconds),
                intakeSlow(),
                spinUp(),
                new SequentialCommandGroup(
                        follow(flower1ToShoot1, PATH_SPEED_FRACTION, extendedTimeoutMs),
                        settleAt(shoot1),
                        shoot(shootSeconds)));
        return new SequentialCommandGroup(
                untilSecondsLeft(scoring, parkReserveSeconds),
                // The cutoff can interrupt a spin-up before shoot() gets to stop it.
                new InstantCommand(shooter::stop, shooter),
                intakeOff(),
                // Retract for parking, including an early cutoff during the FLOWER cycle.
                retractSplitter(),
                follow(shoot1ToStop1, PATH_SPEED_FRACTION, extendedTimeoutMs));
    }
}
