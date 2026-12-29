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

/** Shoot at SHOOT_2, collect FLOWER_2, return for the second shot, then park at STOP_2. */
abstract class CooperationUpAuto extends BaseAuto {
    CooperationUpAuto(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected final Pose startPose() {
        return alliancePose(Red.START_2, Blue.START_2);
    }

    protected final Command buildCooperationUp(double shootSeconds, double flowerSeconds,
            double firstWaitSeconds, double secondWaitSeconds, long extendedTimeoutMs,
            double parkReserveSeconds) {
        Pose start = startPose();
        Pose shoot2 = alliancePose(Red.SHOOT_2, Blue.SHOOT_2);
        Pose flowerPrep2 = alliancePose(Red.FLOWER_PREP_2, Blue.FLOWER_PREP_2);
        Pose flower2 = alliancePose(Red.FLOWER_2, Blue.FLOWER_2);
        Pose park = alliancePose(Red.STOP_2, Blue.STOP_2);

        Path start2ToShoot2 = curve(start,
                alliancePose(Red.START_2_TO_SHOOT_2_CTRL, Blue.START_2_TO_SHOOT_2_CTRL), shoot2);
        Path shoot2ToFlowerPrep2 = line(shoot2, flowerPrep2);
        Path flowerPrep2ToFlower2 = line(flowerPrep2, flower2,
                Interpolator.constant(flower2.heading()));
        Path flower2ToShoot2 = curve(flower2,
                alliancePose(Red.FLOWER_2_TO_SHOOT_2_CTRL, Blue.FLOWER_2_TO_SHOOT_2_CTRL), shoot2);
        Path shoot2ToStop2 = line(shoot2, park,
                Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(shoot2.heading(), park.heading()))
                        .until(1.0, Interpolator.constant(park.heading())));

        Command scoring = new SequentialCommandGroup(
                intakeSlow(),
                spinUp(),
                new SequentialCommandGroup(
                        follow(start2ToShoot2, PATH_SPEED_FRACTION, extendedTimeoutMs),
                        settleAt(shoot2),
                        waitSeconds(firstWaitSeconds),
                        shoot(shootSeconds)),
                deploySplitter(),
                follow(shoot2ToFlowerPrep2),
                intakeOn(),
                follow(flowerPrep2ToFlower2),
                waitSeconds(flowerSeconds),
                intakeSlow(),
                spinUp(),
                new SequentialCommandGroup(
                        follow(flower2ToShoot2, PATH_SPEED_FRACTION, extendedTimeoutMs),
                        settleAt(shoot2),
                        waitSeconds(secondWaitSeconds),
                        shoot(shootSeconds)));
        return new SequentialCommandGroup(
                untilSecondsLeft(scoring, parkReserveSeconds),
                new InstantCommand(shooter::stop, shooter),
                intakeOff(),
                retractSplitter(),
                follow(shoot2ToStop2, PATH_SPEED_FRACTION, extendedTimeoutMs));
    }
}
