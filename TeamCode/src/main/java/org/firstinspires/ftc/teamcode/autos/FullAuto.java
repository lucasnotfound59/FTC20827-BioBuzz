package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.autos.Points.Blue;
import org.firstinspires.ftc.teamcode.autos.Points.Red;
import org.firstinspires.ftc.teamcode.utils.Alliance;

/** Shoot the preload at SHOOT_1 and both FLOWER loads at SHOOT_2, then park at STOP_1. */
abstract class FullAuto extends BaseAuto {
    FullAuto(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected final Pose startPose() {
        return alliancePose(Red.START, Blue.START);
    }

    protected final Command buildFull(double shootSeconds, double flowerSeconds,
            double waitAtShoot2Seconds, long extendedTimeoutMs, double parkReserveSeconds) {
        Pose start = startPose();
        Pose shoot1 = alliancePose(Red.SHOOT_1, Blue.SHOOT_1);
        Pose flowerPrep1 = alliancePose(Red.FLOWER_PREP_1, Blue.FLOWER_PREP_1);
        Pose flower1 = alliancePose(Red.FLOWER_1, Blue.FLOWER_1);
        Pose shoot2 = alliancePose(Red.SHOOT_2, Blue.SHOOT_2);
        Pose flowerPrep2 = alliancePose(Red.FLOWER_PREP_2, Blue.FLOWER_PREP_2);
        Pose flower2 = alliancePose(Red.FLOWER_2, Blue.FLOWER_2);
        Pose park = alliancePose(Red.STOP_1, Blue.STOP_1);

        // RED Full uses fixed collection headings. BLUE follows the tuned waypoint headings.
        boolean red = alliance == Alliance.RED;
        Path startToShoot1 = line(start, shoot1);
        Path shoot1ToFlowerPrep1 = curve(shoot1,
                alliancePose(Red.SHOOT_1_TO_FLOWER_PREP_1_CTRL, Blue.SHOOT_1_TO_FLOWER_PREP_1_CTRL), flowerPrep1,
                Interpolator.linear(shoot1.heading(), red ? Math.toRadians(180) : flowerPrep1.heading()));
        Path flowerPrep1ToFlower1 = line(flowerPrep1, flower1,
                Interpolator.constant(red ? Math.toRadians(180) : flower1.heading()));
        Path flower1ToShoot2 = Paths.curve(flower1,
                alliancePose(Red.FLOWER_1_TO_SHOOT_2_CTRL_A, Blue.FLOWER_1_TO_SHOOT_2_CTRL_A),
                alliancePose(Red.FLOWER_1_TO_SHOOT_2_CTRL_B, Blue.FLOWER_1_TO_SHOOT_2_CTRL_B), shoot2)
                .heading(Interpolator.piecewise()
                        .until(0.3,
                                Interpolator.linear(flower1.heading(), shoot2.heading()))
                        .until(1.0, Interpolator.constant(shoot2.heading())));
        Path shoot2ToFlowerPrep2 = line(shoot2, flowerPrep2);
        Path flowerPrep2ToFlower2 = line(flowerPrep2, flower2,
                Interpolator.constant(red ? Math.toRadians(90) : flower2.heading()));
        Path flower2ToShoot2 = line(flower2, shoot2);
        Path shoot2ToPark = line(shoot2, park);

        Command scoring = new SequentialCommandGroup(
                intakeSlow(),
                // 1. Preload at shooting position 1.
                spinUp(),
                new SequentialCommandGroup(
                        follow(startToShoot1),
                        settleAt(shoot1),
                        shoot(shootSeconds)),
                // 2. FLOWER 1: splitter down on the way to the prep point.
                new SequentialCommandGroup(deploySplitter(), follow(shoot1ToFlowerPrep1)),
                collectAtFlower(flowerPrep1ToFlower1, flowerSeconds),
                // 3. Shooting position 2 (the splitter stays down).
                spinUp(),
                new SequentialCommandGroup(
                        follow(flower1ToShoot2, PATH_SPEED_FRACTION, extendedTimeoutMs),
                        settleAt(shoot2),
                        waitSeconds(waitAtShoot2Seconds),
                        shoot(shootSeconds)),
                // 4. FLOWER 2 (the splitter is still down).
                follow(shoot2ToFlowerPrep2),
                collectAtFlower(flowerPrep2ToFlower2, flowerSeconds),
                // 5. Back to shooting position 2.
                spinUp(),
                new SequentialCommandGroup(
                        follow(flower2ToShoot2),
                        settleAt(shoot2),
                        waitSeconds(waitAtShoot2Seconds),
                        shoot(shootSeconds)));
        return scoreThenPark(scoring, parkReserveSeconds,
                follow(shoot2ToPark, PATH_SPEED_FRACTION, extendedTimeoutMs));
    }

    /** Collects at the FLOWER after deployment was commanded on approach. */
    private Command collectAtFlower(Path path, double flowerSeconds) {
        return new SequentialCommandGroup(
                intakeOn(),
                follow(path),
                waitSeconds(flowerSeconds),
                intakeSlow());
    }
}
