package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.autos.Points.Blue;
import org.firstinspires.ftc.teamcode.autos.Points.Red;
import org.firstinspires.ftc.teamcode.utils.Alliance;

/** Shoot the preload at SHOOT_2, wait for the partner, then park at STOP_2. */
abstract class LeastAuto extends BaseAuto {
    LeastAuto(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected final Pose startPose() {
        return alliancePose(Red.START_2, Blue.START_2);
    }

    protected final Command buildLeast(double waitBeforeShootSeconds, double waitBeforeParkSeconds,
            double shootSeconds, double parkReserveSeconds) {
        Pose start = startPose();
        Pose shoot2 = alliancePose(Red.SHOOT_2, Blue.SHOOT_2);
        Pose park = alliancePose(Red.STOP_2, Blue.STOP_2);

        Path startToShoot2 = line(start, shoot2);
        // Turns from the shooting heading to STOP_2's heading on the way in.
        Path shoot2ToPark = line(shoot2, park);

        Command scoring = new SequentialCommandGroup(
                intakeSlow(),
                spinUp(),
                new SequentialCommandGroup(
                        follow(startToShoot2),
                        settleAt(shoot2),
                        waitSeconds(waitBeforeShootSeconds),
                        shoot(shootSeconds)),
                waitSeconds(waitBeforeParkSeconds));
        return scoreThenPark(scoring, parkReserveSeconds, follow(shoot2ToPark));
    }
}
