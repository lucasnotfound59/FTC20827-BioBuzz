package org.firstinspires.ftc.teamcode.autos;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;

import org.firstinspires.ftc.teamcode.utils.Alliance;

/** Blue timing for {@link LeastAuto}. Set in Panels before INIT. */
@Configurable
@Autonomous(name = "Blue Least Auto", group = "Blue", preselectTeleOp = "Field-Centric")
public final class BlueLeastAuto extends LeastAuto {
    // ---------- Cooperation timing: set these in Panels before INIT ----------
    // Seconds to wait at shooting position 2 before shooting, e.g. for the partner to tip the HIVE.
    public static double WAIT_BEFORE_SHOOT_SECONDS = 1.5;
    // Seconds to wait after shooting before driving to PARK, e.g. to stay out of the partner's way.
    public static double WAIT_BEFORE_PARK_SECONDS = 0;

    public static double SHOOT_SECONDS = 3.0;
    // Whatever is still running (waits included) is cut off this long before the end of AUTO,
    // so the drive to PARK always gets its time.
    public static double PARK_RESERVE_SECONDS = 4.0;

    public BlueLeastAuto() {
        super(Alliance.BLUE);
    }

    @Override
    protected Command buildRoutine() {
        return buildLeast(WAIT_BEFORE_SHOOT_SECONDS, WAIT_BEFORE_PARK_SECONDS, SHOOT_SECONDS,
                PARK_RESERVE_SECONDS);
    }
}
