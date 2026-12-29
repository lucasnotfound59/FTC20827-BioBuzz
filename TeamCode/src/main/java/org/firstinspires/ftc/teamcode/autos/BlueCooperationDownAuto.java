package org.firstinspires.ftc.teamcode.autos;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.utils.Alliance;

/** Blue timing for {@link CooperationDownAuto}. Set in Panels before INIT. */
@Configurable
@Autonomous(name = "Blue Cooperation Down Auto", group = "Blue", preselectTeleOp = "Field-Centric")
public final class BlueCooperationDownAuto extends CooperationDownAuto {
    public static double SHOOT_SECONDS = 2.0;
    public static double FLOWER_SECONDS = 2.0;
    public static double GARDEN_SECONDS = 2.0;
    // Set in Panels before INIT: hold after GardenToShoot1 settles, before shooting.
    public static double WAIT_AFTER_GARDEN_TO_SHOOT_1_SECONDS = 10.0;
    public static long LONG_PATH_TIMEOUT_MS = 8000;
    // Interrupt collection, waits and shooting with this much AUTO time left for parking.
    public static double PARK_RESERVE_SECONDS = 4.0;

    public BlueCooperationDownAuto() {
        super(Alliance.BLUE);
    }

    @Override
    protected Command buildRoutine() {
        return buildCooperationDown(SHOOT_SECONDS, FLOWER_SECONDS, GARDEN_SECONDS,
                WAIT_AFTER_GARDEN_TO_SHOOT_1_SECONDS, LONG_PATH_TIMEOUT_MS, PARK_RESERVE_SECONDS);
    }
}
