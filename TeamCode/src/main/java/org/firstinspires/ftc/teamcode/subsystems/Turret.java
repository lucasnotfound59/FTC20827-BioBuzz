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
 * 云台：一个 Axon Mini MK2 舵机通过齿轮带动云台转动。
 * AUTO 和 TeleOp 在 START 后根据里程计跟踪本联盟的 CELL。TeleOp 中操作手（gamepad 2）
 * 按一下方向键下切换自瞄与手动。INIT 时舵机保持释放。
 *
 * <h3>两种“角度”，不要混淆</h3>
 * <ul>
 * <li><b>舵机位置</b>（0.0 ~ 1.0）：发给舵机的指令。0.5 是舵机行程的正中间。</li>
 * <li><b>云台角度</b>（自瞄方法用的角度）：相对机器人本身，逆时针为正：
 *     0° = 车头，90° = 车左侧，-90°（= 270°）= 车右侧，180° = 车尾。</li>
 * </ul>
 *
 * <h3>自瞄的对应关系</h3>
 * 舵机位置 {@link #CENTER_POSITION} 对应正车头（0°）。1:1 齿轮比、360° 行程下，舵机位置每变化
 * 0.1，云台转 36°。指令被限制在车头左右 ±70°（ANGLE_LIMIT_DEGREES），换算成舵机位置约为
 * CENTER_POSITION ± 0.194，不会到达行程两端。
 *
 * <h3>目标在范围外（车侧后方、车尾）</h3>
 * 云台停在离目标较近的一侧边界（+70° 或 -70°），同时 {@link #isTargetOutOfRange()} 返回 true，
 * TeleOp 和 AUTO 据此不开闸门，避免朝错误方向射球。目标在正车尾附近时，+179° 和 -179° 只差 2°，
 * 却对应相反的两侧边界，里程计噪声会让云台左右来回甩 140°。所以在正车尾左右
 * {@link #REAR_HOLD_DEGREES} 以内，云台保持当前这一侧不换边。
 *
 * <h3>换算公式</h3>
 * 舵机位置 = CENTER_POSITION + 云台偏移角 / DEGREES_PER_SERVO_RANGE。
 * DEGREES_PER_SERVO_RANGE 可在 Panels 实时调：方向对但角度成比例偏大/偏小时，
 * 新值 = 当前值 × 命令角度 / 实际角度。
 *
 * <h3>转动方向</h3>
 * 正角指向车左侧，负角指向车右侧。实测转向与目标相反时，
 * 调整 {@link #REVERSED} 后重新 INIT。
 *
 * <h3>停稳后不抖动（指令死区）</h3>
 * 底盘停转后里程计仍会有微小噪声，算出的指令角会在零点几度内来回抖，如果每个循环都
 * 给舵机发新位置，云台就会一直微动、停不下来。{@link #MIN_POSITION_STEP} 是指令死区：
 * 目标位置和上一次指令相差小于它时不重复发指令。真正的大角度移动（含缓慢跟踪）远超
 * 死区，不受影响。
 */
@Configurable
public final class Turret extends SubsystemBase {
    // ---------- 自瞄用的几何常量 ----------

    // 云台指令相对正车头的最大偏转角：±70°，保护云台机构/线束行程。
    private static final double ANGLE_LIMIT_DEGREES = 70.0;
    // 目标超过边界这么多度才算“够不着”，回到 ±70° 以内才解除，避免目标正好在边界时闸门反复开关。
    private static final double OUT_OF_RANGE_MARGIN_DEGREES = 3.0;
    // 直连齿轮比 1:1。
    private static final double SERVO_TO_TURRET_RATIO = 1.0;
    // 舵机在 PWM 500~2500 µs 之间转过的角度（Servo 模式，配合 Axon 编程器的设置）。
    // 默认按 360° 换算，装车后用实际行程校准。
    private static final double SERVO_TRAVEL_DEGREES = 360.0;

    // ---------- 以下参数可以在 Panels 里实时调（重启机器人控制器 App 后恢复为这里的值） ----------

    // 云台正对车头时的舵机位置。
    public static double CENTER_POSITION = 0.45;
    // 舵机位置从 0 到 1 云台转过的角度 = 舵机全行程 / 齿轮比（360° / 1 = 360°）。
    // 自瞄方向正确但角度成比例偏大/偏小时在 Panels 调：新值 = 当前值 × 命令角度 / 实际角度。
    // setAngleDegrees 每次都读，Panels 改完立即生效；非正数或 NaN 时忽略角度指令。
    public static double DEGREES_PER_SERVO_RANGE = SERVO_TRAVEL_DEGREES / SERVO_TO_TURRET_RATIO;
    // 舵机方向。目标与实测转向相反时翻转此值；改完重新 INIT。
    public static boolean REVERSED = true;
    // 指令死区：目标舵机位置和上一次指令相差小于这个值时不重复发指令（见 setAngleDegrees）。
    // 0.002 ≈ 云台 0.72°（按 360° 量程）。底盘停转后若云台还在微微抖动，调大；瞄缓慢移动
    // 的目标跟不上时调小。两个方向对称，不影响大角度跟踪（顺时针、逆时针都转得到）。
    public static double MIN_POSITION_STEP = 0.002;
    // 目标在正车尾左右这么多度以内时，云台保持当前停靠的那一侧，不换边。
    // 停在边界时仍左右来回甩就调大；目标已明显绕到另一侧、云台却迟迟不换边就调小。
    public static double REAR_HOLD_DEGREES = 20.0;

    private final ServoImplEx turret;
    // 最近一次命令的云台角度（不是测量值）。第一次命令之前是 NaN。
    private double commandedAngleDegrees = Double.NaN;
    // 最近一次发给舵机的位置指令（不是测量值）。第一次命令之前是 NaN。
    private double commandedPosition = Double.NaN;
    // 目标超出范围时云台停在哪一侧：+1 = 左侧边界，-1 = 右侧边界，0 = 目标在范围内。
    private double limitSide = 0.0;
    private boolean targetOutOfRange;

    /** INIT 时构造：舵机不出力，可以用手摆云台（规则要求 INIT 后机器人不能自己动）。 */
    public Turret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(ServoImplEx.class, "turret");
        release();
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret.setDirection(REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    /** 关掉舵机 PWM，舵机不出力，可以用手转。AUTO 结束保护和 STOP 时调用。 */
    public void release() {
        turret.setPwmDisable();
    }

    // ==================== 自瞄 ====================

    /** 将云台转到正车头。舵机位置为 CENTER_POSITION，也用于物理对中校准。 */
    public void lockTurret() {
        setAngleDegrees(0.0);
    }

    /**
     * 自瞄：让云台指向场地上的目标点。
     *
     * <p>坐标系是队伍的 Pedro 场地坐标（英寸、弧度、逆时针为正）。方向是从机器人中心
     * （robotPose 的位置）算的，不是从云台转轴算的，所以转轴离车中心越远、目标越近，误差越大。
     *
     * @param robotPose 机器人当前位姿（里程计给的）
     * @param target    目标点（例如 HIVE 上的 cell），只用它的 x、y
     */
    public void aimAt(Pose robotPose, Pose target) {
        aimAt(robotPose, target, 0.0);
    }

    /**
     * 自瞄，另加一个人工微调角（度，正值向车左侧）。微调角直接加在算出的方位角上，
     * 用于现场修正固定的瞄准偏差；超出行程的部分由 setAngleDegrees 截断。
     */
    public void aimAt(Pose robotPose, Pose target, double trimDegrees) {
        if (robotPose == null || target == null) {
            return;
        }
        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();
        // 位姿无效，或者机器人正好在目标点上（方向无定义）：保持上一次的指令不动。
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || (dx == 0.0 && dy == 0.0)) {
            return;
        }
        // 目标在场地上的方向 - 车头在场地上的方向 = 目标相对车头的角度，也就是“云台角度”。
        double robotRelativeBearing = Math.atan2(dy, dx) - robotPose.heading();
        setAngleDegrees(Math.toDegrees(robotRelativeBearing) + trimDegrees);
    }

    /**
     * 让云台转到指定的“云台角度”（相对机器人，0° = 车头，逆时针为正）。
     * 归一化后限制在车头 ±ANGLE_LIMIT_DEGREES（70°），超出时停在一侧边界（见类注释）。
     */
    public void setAngleDegrees(double angleDegrees) {
        double centerPosition = CENTER_POSITION;
        double degreesPerServoRange = DEGREES_PER_SERVO_RANGE;
        // 角度或比例不是有限数、比例为非正数，或者 Panels 里把 CENTER_POSITION 调到了 0~1 以外：忽略这次指令。
        if (!Double.isFinite(angleDegrees) || !isValidCenter(centerPosition)
                || !Double.isFinite(degreesPerServoRange) || degreesPerServoRange <= 0.0) {
            return;
        }

        // 归一化到 -180°~+180°，再按 ±70° 限位。
        double offsetDegrees = limitOffset(AngleUnit.normalizeDegrees(angleDegrees));
        double newPosition = Range.clip(centerPosition + offsetDegrees / degreesPerServoRange, 0.0, 1.0);

        // 忽略里程计噪声引起的微小变化。
        if (Double.isFinite(commandedPosition)
                && Math.abs(newPosition - commandedPosition) < MIN_POSITION_STEP) {
            return;
        }
        moveServo(newPosition);
        // 记下实际命令的云台角度（已经过限制和截断），给遥测用。
        commandedAngleDegrees = (newPosition - centerPosition) * degreesPerServoRange;
    }

    /**
     * 目标是否够不着：超过 ±73° 时变为 true，回到 ±70° 以内才恢复 false。
     * 为 true 时云台停在边界，没有对准目标，不应开闸门。
     * 不代表舵机已经转到位（舵机没有位置反馈）。还没有角度指令时为 false。
     */
    public boolean isTargetOutOfRange() {
        return targetOutOfRange;
    }

    /**
     * 最近一次命令的云台角度（0° = 车头，范围 -70°~+70°），第一次命令之前是 NaN。
     * 这是命令值不是测量值，遥测 "Turret angle command (deg)" 显示的就是它。
     */
    public double getCommandedAngleDegrees() {
        return commandedAngleDegrees;
    }

    /** 最近一次发给舵机的位置指令（0~1），第一次命令之前是 NaN。命令值不是测量值。 */
    public double getCommandedPosition() {
        return commandedPosition;
    }

    // ==================== 内部 ====================

    // 把归一化后的角度限制到 ±70°，并记录目标是否超出范围、停在哪一侧。
    private double limitOffset(double offsetDegrees) {
        if (Math.abs(offsetDegrees) <= ANGLE_LIMIT_DEGREES) {
            limitSide = 0.0;
            targetOutOfRange = false;
            return offsetDegrees;
        }
        if (Math.abs(offsetDegrees) > ANGLE_LIMIT_DEGREES + OUT_OF_RANGE_MARGIN_DEGREES) {
            targetOutOfRange = true;
        }
        double side = Math.signum(offsetDegrees);
        boolean nearRear = Math.abs(offsetDegrees) > 180.0 - REAR_HOLD_DEGREES;
        // 已经停在一侧、目标又在正车尾附近：保持这一侧，避免噪声让云台左右来回甩。
        if (limitSide == 0.0 || !nearRear) {
            limitSide = side;
        }
        return limitSide * ANGLE_LIMIT_DEGREES;
    }

    // 发位置并确保 PWM 打开（release() 之后舵机是关着的）。SDK 会缓存，重复调用不会多发指令。
    private void moveServo(double position) {
        turret.setPosition(position);
        turret.setPwmEnable();
        commandedPosition = position;
    }

    /** CENTER_POSITION 必须是合法的舵机位置（0~1）。 */
    private static boolean isValidCenter(double position) {
        return position >= 0.0 && position <= 1.0;
    }
}
