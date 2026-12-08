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
 * AUTO 和 TeleOp 在 START 后根据里程计跟踪本联盟的 CELL。TeleOp 按一下方向键左
 * 切换自瞄与锁车尾。INIT 时舵机保持释放。
 *
 * <h3>两种“角度”，不要混淆</h3>
 * <ul>
 * <li><b>舵机位置</b>（0.0 ~ 1.0）：发给舵机的指令。0.5 是舵机行程的正中间。</li>
 * <li><b>云台角度</b>（自瞄方法用的角度）：相对机器人本身，逆时针为正：
 *     0° = 车头，90° = 车左侧，-90°（= 270°）= 车右侧，180° = 车尾。</li>
 * </ul>
 *
 * <h3>自瞄的对应关系</h3>
 * 将舵机置于 0.5 时，云台应正对车尾。软件以车尾 180° 为中位，可向两侧各转 90°：
 * <pre>
 *   舵机位置    云台角度    实际方向
 *   0.05         90°        车左侧
 *   0.50        180°        车尾（锁定）
 *   0.95        270°        车右侧
 * </pre>
 * 目标在车头那半圈时，云台停在左侧或右侧极限。
 *
 * <h3>换算公式</h3>
 * 舵机位置 = CENTER_POSITION + 云台偏移角 / DEGREES_PER_SERVO_RANGE，
 * 默认 360° / 1.8 = 200°，即舵机位置从 0 走到 1，云台转 200°，±90° 对应舵机 0.5 ± 0.45。
 * DEGREES_PER_SERVO_RANGE 可在 Panels 实时调：方向对但角度成比例偏大/偏小时，
 * 新值 = 当前值 × 命令角度 / 实际角度。
 *
 * <h3>转动方向</h3>
 * 相对车尾的正偏角指向车右侧，负偏角指向车左侧。实测转向与目标相反时，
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

    // 舵机在 CENTER_POSITION 时，云台相对车头朝向 180°（正车尾）。
    private static final double CENTER_ANGLE_DEGREES = 180.0;
    // 自瞄时云台从居中位置向左、向右各最多转多少度。
    private static final double MAX_OFFSET_DEGREES = 90.0;
    // 齿轮比：舵机转 1.8° 云台转 1°（云台齿轮齿数 / 舵机齿轮齿数）。齿轮换了要改这里。
    private static final double SERVO_TO_TURRET_RATIO = 1.8;
    // 舵机在 PWM 500~2500 µs 之间转过的角度（Servo 模式，配合 Axon 编程器的设置）。
    // 注意：goBILDA 规格写的是 350°（0.175°/µs），这里按 360° 算，两端约差 2.5°，待实测决定。
    private static final double SERVO_TRAVEL_DEGREES = 360.0;

    // ---------- 以下参数可以在 Panels 里实时调（重启机器人控制器 App 后恢复为这里的值） ----------

    // 云台正对车尾时的舵机位置。
    // 只能在 0.45~0.55 之间微调：超出后有一侧转不到 90°（代码会截断）。
    public static double CENTER_POSITION = 0.5;
    // 舵机位置从 0 到 1 云台转过的角度 = 舵机全行程 / 齿轮比（360° / 1.8 = 200°）。
    // 自瞄方向正确但角度成比例偏大/偏小时在 Panels 调：新值 = 当前值 × 命令角度 / 实际角度。
    // setAngleDegrees 每次都读，Panels 改完立即生效；非正数或 NaN 时忽略角度指令。
    public static double DEGREES_PER_SERVO_RANGE = SERVO_TRAVEL_DEGREES / SERVO_TO_TURRET_RATIO;
    // 舵机方向。目标与实测转向相反时翻转此值；改完重新 INIT。
    public static boolean REVERSED = true;
    // 防甩动区：目标在车头附近这么多度以内时（左右两边都够不到），云台保持在当前所在的那一侧极限，
    // 不会因为航向的微小抖动在 +90° 和 -90° 之间来回甩 180°。0 = 关闭；最大 90，不影响能瞄到的角度。
    public static double FRONT_HYSTERESIS_DEG = 30.0;
    // 指令死区：目标舵机位置和上一次指令相差小于这个值时不重复发指令（见 setAngleDegrees）。
    // 0.002 ≈ 云台 0.4°（按 200° 量程）。底盘停转后若云台还在微微抖动，调大；瞄缓慢移动
    // 的目标跟不上时调小。两个方向对称，不影响大角度跟踪（顺时针、逆时针都转得到）。
    public static double MIN_POSITION_STEP = 0.002;

    private final ServoImplEx turret;
    // 最近一次命令的云台角度（不是测量值）。第一次命令之前是 NaN。
    private double commandedAngleDegrees = Double.NaN;
    // 最近一次发给舵机的位置指令（不是测量值）。第一次命令之前是 NaN。
    private double commandedPosition = Double.NaN;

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

    /** 将云台转到车尾（舵机 CENTER_POSITION），也用于物理对中校准。 */
    public void lockTurret() {
        setAngleDegrees(CENTER_ANGLE_DEGREES);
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
        setAngleDegrees(Math.toDegrees(robotRelativeBearing));
    }

    /**
     * 让云台转到指定的“云台角度”（相对机器人，0° = 车头，逆时针为正）。
     * 将目标换算成相对车尾的偏角，限制在车尾两侧各 90° 以内。
     */
    public void setAngleDegrees(double angleDegrees) {
        double centerPosition = CENTER_POSITION;
        double degreesPerServoRange = DEGREES_PER_SERVO_RANGE;
        // 角度或比例不是有限数、比例为非正数，或者 Panels 里把 CENTER_POSITION 调到了 0~1 以外：忽略这次指令。
        if (!Double.isFinite(angleDegrees) || !isValidCenter(centerPosition)
                || !Double.isFinite(degreesPerServoRange) || degreesPerServoRange <= 0.0) {
            return;
        }

        // 第 1 步：求目标相对车尾的偏角。90° → -90°（车左侧），270° → +90°（车右侧）。
        double centerOffsetDegrees = AngleUnit.normalizeDegrees(angleDegrees % 360.0 - CENTER_ANGLE_DEGREES);
        // 第 2 步：限制在 ±90° 以内。车头半圈的目标会被限制到侧边极限。
        double limitedOffsetDegrees = Range.clip(centerOffsetDegrees, -MAX_OFFSET_DEGREES, MAX_OFFSET_DEGREES);
        // 第 3 步：防甩动。目标在正车头附近时，左右两边都够不到，偏移角的正负号会随航向抖动来回跳，
        // 云台就会在 +90° 和 -90° 之间甩 180°。这时保持云台当前所在的那一侧，不换边。
        double band = Range.clip(FRONT_HYSTERESIS_DEG, 0.0, 180.0 - MAX_OFFSET_DEGREES);
        double currentOffsetDegrees = commandedAngleDegrees - CENTER_ANGLE_DEGREES;
        if (Math.abs(centerOffsetDegrees) > 180.0 - band && currentOffsetDegrees != 0.0
                && Double.isFinite(currentOffsetDegrees)) {
            limitedOffsetDegrees = Math.copySign(MAX_OFFSET_DEGREES, currentOffsetDegrees);
        }
        // 第 4 步：云台角度 → 舵机位置。偏移角 / 200° 就是舵机位置要偏离中位多少；
        // 再保证最终位置不超出 0~1（CENTER_POSITION 偏离 0.5 时，有一侧会被截断）。
        double offset = Range.clip(limitedOffsetDegrees / degreesPerServoRange,
                -centerPosition, 1.0 - centerPosition);
        double newPosition = centerPosition + offset;

        // 第 5 步：指令死区。变化小于死区时保留上一条指令，减少里程计噪声引起的抖动。
        if (Double.isFinite(commandedPosition)
                && Math.abs(newPosition - commandedPosition) < MIN_POSITION_STEP) {
            return;
        }
        moveServo(newPosition);
        // 记下实际命令的云台角度（已经过限制和截断），给遥测和防甩动逻辑用。
        commandedAngleDegrees = CENTER_ANGLE_DEGREES
                + (newPosition - centerPosition) * degreesPerServoRange;
    }

    /**
     * 最近一次命令的云台角度（0° = 车头，实际范围 90°~270°），第一次命令之前是 NaN。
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
