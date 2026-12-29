package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * 云台角度以车头为 0°，向左为正。自瞄和手动都通过 setAngleDegrees 限位并控制舵机。
 * 舵机没有角度反馈，遥测只记录实际发出的指令。
 */
@Configurable
public final class Turret extends SubsystemBase {
    private static final double ANGLE_LIMIT_DEGREES = 70.0;
    private static final double OUT_OF_RANGE_MARGIN_DEGREES = 3.0;

    // Panels 调参。方向在 INIT 读取，其余参数在每次指令时读取。
    public static boolean REVERSED = true;
    public static double CENTER_POSITION = 0.45;
    // 舵机位置从 0 到 1 对应的云台转角。默认按 1:1 传动、360° 行程计算。
    // 校准公式为旧值 × 指令角度 / 实测角度。
    public static double DEGREES_PER_SERVO_RANGE = 360.0;
    public static double MIN_POSITION_STEP = 0.002;
    public static double REAR_HOLD_DEGREES = 20.0;

    private final ServoImplEx turret;
    private double commandedAngleDegrees = Double.NaN;
    private double commandedPosition = Double.NaN;
    private double heldLimitDegrees;
    private boolean targetOutOfRange;

    public Turret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(ServoImplEx.class, "turret");
        release();
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret.setDirection(REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    /** INIT、AUTO 结束保护和 STOP 时释放舵机。 */
    public void release() {
        turret.setPwmDisable();
    }

    public void lockTurret() {
        setAngleDegrees(0.0);
    }

    public void aimAt(Pose robotPose, Pose target) {
        aimAt(robotPose, target, 0.0);
    }

    /** 按 Pedro 场地坐标从机器人中心瞄准，叠加操作手的微调角。 */
    public void aimAt(Pose robotPose, Pose target, double trimDegrees) {
        if (robotPose == null || target == null) {
            return;
        }
        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || (dx == 0.0 && dy == 0.0)) {
            return;
        }
        double bearing = Math.atan2(dy, dx) - robotPose.heading();
        setAngleDegrees(Math.toDegrees(bearing) + trimDegrees);
    }

    public void setAngleDegrees(double angleDegrees) {
        double center = CENTER_POSITION;
        double travel = DEGREES_PER_SERVO_RANGE;
        boolean validCenter = center >= 0.0 && center <= 1.0;
        boolean validTravel = Double.isFinite(travel) && travel > 0.0;
        if (!Double.isFinite(angleDegrees) || !validCenter || !validTravel) {
            return;
        }

        // 先更新闸门所需的超限状态。即使舵机停在原处，目标也可能已越过开闸阈值。
        double angle = limitAngle(AngleUnit.normalizeDegrees(angleDegrees));
        double position = Range.clip(center + angle / travel, 0.0, 1.0);
        if (Double.isFinite(commandedPosition) && Math.abs(position - commandedPosition) < MIN_POSITION_STEP) {
            return;
        }
        turret.setPosition(position);
        turret.setPwmEnable();
        commandedPosition = position;
        commandedAngleDegrees = (position - center) * travel;
    }

    private double limitAngle(double degrees) {
        double magnitude = Math.abs(degrees);
        if (magnitude <= ANGLE_LIMIT_DEGREES) {
            targetOutOfRange = false;
            heldLimitDegrees = 0.0;
            return degrees;
        }

        // 超过 73° 禁止开闸，回到 70° 以内才解除。中间区域沿用上一次判断。
        if (magnitude > ANGLE_LIMIT_DEGREES + OUT_OF_RANGE_MARGIN_DEGREES) {
            targetOutOfRange = true;
        }

        // 目标在车尾附近跨过 ±180° 时，保持原来的一侧，避免云台左右甩动。
        boolean nearRear = magnitude > 180.0 - REAR_HOLD_DEGREES;
        if (!nearRear || heldLimitDegrees == 0.0) {
            heldLimitDegrees = Math.copySign(ANGLE_LIMIT_DEGREES, degrees);
        }
        return heldLimitDegrees;
    }

    public boolean isTargetOutOfRange() {
        return targetOutOfRange;
    }

    public double getCommandedAngleDegrees() {
        return commandedAngleDegrees;
    }

    public double getCommandedPosition() {
        return commandedPosition;
    }
}
