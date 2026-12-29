package org.firstinspires.ftc.teamcode.autos;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.utils.Alliance;

/** Red timing for {@link CooperationUpAuto}. Set in Panels before INIT. */
@Configurable
@Autonomous(name = "Red Cooperation Up Auto", group = "Red", preselectTeleOp = "Field-Centric")
public final class RedCooperationUpAuto extends CooperationUpAuto {
    public static double SHOOT_SECONDS = 2.0;
    public static double FLOWER_SECONDS = 2.0;
    // Set in Panels before INIT: wait at SHOOT_2 after arriving from START_2.
    public static double WAIT_BEFORE_FIRST_SHOOT_SECONDS = 7;
    // Wait before the second shot, after returning from FLOWER_2.
    public static double WAIT_BEFORE_SHOOT_SECONDS = 0.0;
    public static double PARK_RESERVE_SECONDS = 4.0;
    public static long LONG_PATH_TIMEOUT_MS = 8000;

    public RedCooperationUpAuto() {
        super(Alliance.RED);
    }

    @Override
    protected Command buildRoutine() {
        return buildCooperationUp(SHOOT_SECONDS, FLOWER_SECONDS, WAIT_BEFORE_FIRST_SHOOT_SECONDS,
                WAIT_BEFORE_SHOOT_SECONDS, LONG_PATH_TIMEOUT_MS, PARK_RESERVE_SECONDS);
    }
}
