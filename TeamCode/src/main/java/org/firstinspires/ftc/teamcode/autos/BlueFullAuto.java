package org.firstinspires.ftc.teamcode.autos;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.utils.Alliance;

/** Blue timing for {@link FullAuto}. Set in Panels before INIT. */
@Configurable
@Autonomous(name = "Blue Full Auto", group = "Blue", preselectTeleOp = "Field-Centric")
public final class BlueFullAuto extends FullAuto {
    public static double SHOOT_SECONDS = 2;
    // Time stopped at each FLOWER with the intake on (the splitter is already down by then).
    public static double FLOWER_SECONDS = 2.0;
    // Wait at shooting position 2, once the robot is on the point, before each shot there.
    public static double WAIT_BEFORE_SHOOT_2_SECONDS = 1.0;
    public static long LONG_PATH_TIMEOUT_MS = 8000;
    // Whatever is still running is cut off this long before the end of AUTO, so the drive to
    // PARK always gets its time.
    public static double PARK_RESERVE_SECONDS = 4.0;

    public BlueFullAuto() {
        super(Alliance.BLUE);
    }

    @Override
    protected Command buildRoutine() {
        return buildFull(SHOOT_SECONDS, FLOWER_SECONDS, WAIT_BEFORE_SHOOT_2_SECONDS,
                LONG_PATH_TIMEOUT_MS, PARK_RESERVE_SECONDS);
    }
}
