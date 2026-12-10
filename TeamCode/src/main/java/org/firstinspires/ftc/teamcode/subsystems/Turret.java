package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * 云台：一个 Axon Mini MK2 舵机通过齿轮带动云台转动。两种用法同时保留：
 *
 * <ol>
 * <li><b>手动摆位 + 保持（“家”位置）</b>：INIT 时舵机不出力（释放），可以用手把云台摆好；
 *     START 时读舵机第四根反馈线的电压，换算成舵机位置并锁住，这个位置就是“家”。
 *     AUTO 结束后 30 秒内开 TeleOp，会恢复 AUTO 的家位置。</li>
 * <li><b>自瞄</b>：TeleOp 按住 RB/RT 时 {@link #aimAt} 指向 HIVE 上的 cell；按住 D-pad 左
 *     {@link #lockTurret()} 锁到车头。松开后 {@link #returnHome()} 回到家位置。</li>
 * </ol>
 *
 * <h3>两种“角度”，不要混淆</h3>
 * <ul>
 * <li><b>舵机位置</b>（0.0 ~ 1.0）：发给舵机的指令。0.5 是舵机行程的正中间。</li>
 * <li><b>云台角度</b>（自瞄方法用的角度）：相对机器人本身，逆时针为正：
 *     0° = 车头，90° = 车左侧，-90°（= 270°）= 车右侧，180° = 车尾。</li>
 * </ul>
 *
 * <h3>自瞄的对应关系</h3>
 * 之前的物理校准：调用 {@link #lockTurret()} 让舵机停在 0.5，再把云台齿轮对到车头啮合。
 * 所以舵机 0.5 = 云台 0°（车头），自瞄只能在车头左右各 90° 内转：
 * <pre>
 *   舵机位置    云台角度    实际方向
 *   0.05        -90°        车右侧
 *   0.50          0°        车头（锁定 / 没有家位置时的待机）
 *   0.95        +90°        车左侧
 * </pre>
 * 车尾那半圈转不到，目标在那里时云台停在左或右 90° 的极限。换了齿轮或重新啮合后要重新校准。
 *
 * <h3>换算公式</h3>
 * 舵机位置 = CENTER_POSITION + 云台偏移角 / TURRET_DEGREES_PER_SERVO_RANGE，
 * 其中 TURRET_DEGREES_PER_SERVO_RANGE = 舵机全行程 / 齿轮比 = 360° / 1.8 = 200°，
 * 即舵机位置从 0 走到 1，云台转 200°。所以 ±90° 对应舵机 0.5 ± 0.45。
 */
@Configurable
public final class Turret extends SubsystemBase {
    // ---------- 自瞄用的几何常量 ----------

    // 云台居中（舵机在 CENTER_POSITION）时指向的方向，用“云台角度”表示。0° = 车头。
    private static final double CENTER_ANGLE_DEGREES = 0.0;
    // 自瞄时云台从居中位置向左、向右各最多转多少度。
    private static final double MAX_OFFSET_DEGREES = 90.0;
    // 齿轮比：舵机转 1.8° 云台转 1°（云台齿轮齿数 / 舵机齿轮齿数）。齿轮换了要改这里。
    private static final double SERVO_TO_TURRET_RATIO = 1.8;
    // 舵机在 PWM 500~2500 µs 之间转过的角度（Servo 模式，配合 Axon 编程器的设置）。
    // 注意：goBILDA 规格写的是 350°（0.175°/µs），这里按 360° 算，两端约差 2.5°，待实测决定。
    private static final double SERVO_TRAVEL_DEGREES = 360.0;
    // 舵机位置从 0 到 1，云台转过的角度 = 舵机全行程 / 齿轮比（当前 200°）。
    private static final double TURRET_DEGREES_PER_SERVO_RANGE =
            SERVO_TRAVEL_DEGREES / SERVO_TO_TURRET_RATIO;
    // 反馈电压标定用的两个舵机位置（两端各留 0.05，避免顶到机械极限）。
    private static final double MIN_POSITION = 0.05;
    private static final double MAX_POSITION = 0.95;

    // ---------- 以下参数可以在 Panels 里实时调（重启机器人控制器 App 后恢复为这里的值） ----------

    // 云台正对车头时的舵机位置。之前用 lockTurret() + 物理对中校准为 0.5。
    // 只能在 0.45~0.55 之间微调：超出后有一侧转不到 90°（代码会截断）。
    public static double CENTER_POSITION = 0.5;
    // 舵机方向。false：舵机位置变大时云台逆时针转（往车左侧）。
    // 实测给一个左边的目标，如果云台往右转，就改成 true。只在构造时读取，改完要重新 INIT。
    public static boolean REVERSED = false;
    // 防甩动区：目标在车尾附近这么多度以内时（左右两边都够不到），云台保持在当前所在的那一侧极限，
    // 不会因为航向的微小抖动在 +90° 和 -90° 之间来回甩 180°。0 = 关闭；最大 90，不影响能瞄到的角度。
    public static double REAR_HYSTERESIS_DEG = 30.0;
    // 舵机第四根线（位置反馈）接的模拟输入名字，在 Robot Configuration 里配置成 Analog Input。
    public static String FEEDBACK_NAME = "turretFeedback";
    // 在当前舵机方向下，实测舵机位置 0.05 和 0.95 时反馈线的电压。
    // 没填（负数）时读不出摆放位置：START 不会锁住，云台保持释放，直到第一次自瞄/锁定。
    // 注意 Panels 里改的值重启后会丢，测好后要写回这里。
    public static double VOLTS_AT_POSITION_005 = -1.0;
    public static double VOLTS_AT_POSITION_095 = -1.0;

    private final ServoImplEx turret;
    private final AnalogInput feedback;
    // “家”位置：START 时锁住的舵机位置（手摆的位置，或 AUTO 交接过来的位置）。没有时是 NaN。
    // 自瞄不会改它，松开自瞄后回到这里。AUTO 结束时把它交给 TeleOp。
    private double heldPosition = Double.NaN;
    // 最近一次命令的云台角度（不是测量值）。第一次命令之前是 NaN。
    private double commandedAngleDegrees = Double.NaN;

    /** INIT 时构造：舵机不出力，可以用手摆云台（规则要求 INIT 后机器人不能自己动）。 */
    public Turret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(ServoImplEx.class, "turret");
        release();
        turret.setPwmRange(new PwmControl.PwmRange(500, 2500));
        turret.setDirection(REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        feedback = hardwareMap.tryGet(AnalogInput.class, FEEDBACK_NAME);
    }

    // ==================== 手动摆位 + 保持 ====================

    /** 关掉舵机 PWM，舵机不出力，可以用手转。AUTO 结束保护和 STOP 时调用。 */
    public void release() {
        turret.setPwmDisable();
    }

    private double feedbackVolts() {
        return feedback == null ? Double.NaN : feedback.getVoltage();
    }

    // 反馈电压 → 舵机位置。只在实测的连续电压区间内线性插值，支持电压随角度增大或减小；
    // 没接反馈、没标定或超出区间时返回 NaN。
    private double positionFromVolts(double volts) {
        double start = VOLTS_AT_POSITION_005;
        double end = VOLTS_AT_POSITION_095;
        if (feedback == null || !Double.isFinite(volts) || !Double.isFinite(start)
                || !Double.isFinite(end) || start == end || Math.min(start, end) < 0
                || Math.max(start, end) > feedback.getMaxVoltage()
                || volts < Math.min(start, end) || volts > Math.max(start, end)) {
            return Double.NaN;
        }
        double fraction = (volts - start) / (end - start);
        return MIN_POSITION + fraction * (MAX_POSITION - MIN_POSITION);
    }

    /** INIT 遥测：显示反馈电压，以及 START 时能不能锁住手摆的位置。 */
    public void showPlacement(Telemetry telemetry) {
        double volts = feedbackVolts();
        telemetry.addData("Turret feedback (V)", volts);
        telemetry.addData("Turret", Double.isFinite(positionFromVolts(volts))
                ? "Place by hand; START holds this position" : "Released - check analog input and calibration");
    }

    /** START 时调用：读反馈电压，把云台锁在手摆的位置，并记为家位置。读不出时保持释放。 */
    public void holdCurrentPosition() {
        hold(positionFromVolts(feedbackVolts()));
    }

    /** 锁在指定舵机位置并记为家位置（TeleOp 用它恢复 AUTO 交接过来的位置）。无效值忽略。 */
    public void hold(double position) {
        if (Double.isFinite(position) && position >= 0 && position <= 1) {
            moveServo(position);
            heldPosition = position;
            // 换算成云台角度，给遥测和防甩动逻辑用（假设 CENTER_POSITION 正对车头）。
            commandedAngleDegrees = CENTER_ANGLE_DEGREES
                    + (position - CENTER_POSITION) * TURRET_DEGREES_PER_SERVO_RANGE;
        }
    }

    /** 家位置（舵机位置），没有时是 NaN。AUTO 结束时交给 TeleOp。 */
    public double getHeldPosition() {
        return heldPosition;
    }

    public String getHoldStatus() {
        return Double.isFinite(heldPosition) ? "holding " + heldPosition : "released - no valid position";
    }

    /**
     * 回家：TeleOp 没按 RB/RT 时每个循环调用。有家位置就回到家位置；
     * 没有（反馈没标定）就回中到车头，和以前的待机行为一样。
     */
    public void returnHome() {
        if (Double.isFinite(heldPosition)) {
            moveServo(heldPosition);
            commandedAngleDegrees = CENTER_ANGLE_DEGREES
                    + (heldPosition - CENTER_POSITION) * TURRET_DEGREES_PER_SERVO_RANGE;
        } else {
            center();
        }
    }

    // ==================== 自瞄 ====================

    /** 回中：云台转到车头（舵机 CENTER_POSITION）。 */
    public void center() {
        setAngleDegrees(CENTER_ANGLE_DEGREES);
    }

    /** 锁定云台：转到车头。TeleOp 按住 RB/RT 的同时按住 D-pad 左时调用。也用于物理对中校准。 */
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
        // 位姿无效，或者机器人正好在目标点上（方向无定义）：{@link #setAngleDegrees} 会忽略 NaN，
        // 也就是保持上一次的指令不动。
        setAngleDegrees(angleTo(robotPose, target));
    }

    /**
     * 自瞄角度：从 {@code robotPose} 看向 {@code target} 时云台应有的角度，约定与
     * {@link #setAngleDegrees} 相同（0° = 车头，逆时针为正，-180°~180°）。只做计算、不下发指令；
     * 位姿或方向无效时返回 NaN。
     *
     * <p>{@link #aimAt} 和 Limelight 备用自瞄（{@link TurretAim}）都读这一个换算，所以两种对准
     * 方式比较的是同一个角度，不会因为各写一套公式而出现固定偏差。
     */
    public double angleTo(Pose robotPose, Pose target) {
        if (robotPose == null || target == null) {
            return Double.NaN;
        }
        double dx = target.x() - robotPose.x();
        double dy = target.y() - robotPose.y();
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || (dx == 0.0 && dy == 0.0)) {
            return Double.NaN;
        }
        // 目标在场地上的方向 - 车头在场地上的方向 = 目标相对车头的角度，也就是“云台角度”。
        double robotRelativeBearing = Math.atan2(dy, dx) - robotPose.heading();
        return AngleUnit.normalizeDegrees(Math.toDegrees(robotRelativeBearing));
    }

    /**
     * 让云台转到指定的“云台角度”（相对机器人，0° = 车头，逆时针为正）。
     * 任意角度都可以传，会先换算到 -180°~180°，再限制在 -90°~+90° 以内。不改家位置。
     */
    public void setAngleDegrees(double angleDegrees) {
        double centerPosition = CENTER_POSITION;
        // 角度不是有限数，或者 Panels 里把 CENTER_POSITION 调到了 0~1 以外：忽略这次指令。
        if (!Double.isFinite(angleDegrees) || !isValidCenter(centerPosition)) {
            return;
        }

        // 第 1 步：目标相对“居中方向”（车头）偏了多少度，换算到 -180°~180°。
        // 例：270° → -90°（车右侧），190° → -170°（车尾偏右）。
        double centerOffsetDegrees = AngleUnit.normalizeDegrees(angleDegrees % 360.0 - CENTER_ANGLE_DEGREES);
        // 第 2 步：限制在 ±90° 以内。超出的目标（在车尾那半圈）停在最近的极限。
        double limitedOffsetDegrees = Range.clip(centerOffsetDegrees, -MAX_OFFSET_DEGREES, MAX_OFFSET_DEGREES);
        // 第 3 步：防甩动。目标在正后方附近时，左右两边都够不到，偏移角的正负号会随航向抖动来回跳，
        // 云台就会在 +90° 和 -90° 之间甩 180°。这时保持云台当前所在的那一侧，不换边。
        double band = Range.clip(REAR_HYSTERESIS_DEG, 0.0, 180.0 - MAX_OFFSET_DEGREES);
        double currentOffsetDegrees = commandedAngleDegrees - CENTER_ANGLE_DEGREES;
        if (Math.abs(centerOffsetDegrees) > 180.0 - band && currentOffsetDegrees != 0.0
                && Double.isFinite(currentOffsetDegrees)) {
            limitedOffsetDegrees = Math.copySign(MAX_OFFSET_DEGREES, currentOffsetDegrees);
        }
        // 第 4 步：云台角度 → 舵机位置。偏移角 / 200° 就是舵机位置要偏离中位多少；
        // 再保证最终位置不超出 0~1（CENTER_POSITION 偏离 0.5 时，有一侧会被截断）。
        double offset = Range.clip(limitedOffsetDegrees / TURRET_DEGREES_PER_SERVO_RANGE,
                -centerPosition, 1.0 - centerPosition);
        moveServo(centerPosition + offset);
        // 记下实际命令的云台角度（已经过限制和截断），给遥测和防甩动逻辑用。
        commandedAngleDegrees = CENTER_ANGLE_DEGREES + offset * TURRET_DEGREES_PER_SERVO_RANGE;
    }

    /**
     * 最近一次命令的云台角度（0° = 车头，-90°~+90°），第一次命令之前是 NaN。
     * 这是命令值不是测量值，遥测 "Turret angle command (deg)" 显示的就是它。
     */
    public double getCommandedAngleDegrees() {
        return commandedAngleDegrees;
    }

    /**
     * 反馈线测到的云台角度（约定同 {@link #setAngleDegrees}）。反馈线没接、没标定，或者读数超出
     * 标定区间时返回 NaN。这是测量值，比命令值更适合和相机看到的偏差做比较（舵机跟在指令后面，
     * 命令值会超前于真实角度）。
     */
    public double getMeasuredAngleDegrees() {
        double position = positionFromVolts(feedbackVolts());
        if (!Double.isFinite(position)) {
            return Double.NaN;
        }
        return CENTER_ANGLE_DEGREES + (position - CENTER_POSITION) * TURRET_DEGREES_PER_SERVO_RANGE;
    }

    // ==================== 内部 ====================

    // 发位置并确保 PWM 打开（release() 之后舵机是关着的）。SDK 会缓存，重复调用不会多发指令。
    private void moveServo(double position) {
        turret.setPosition(position);
        turret.setPwmEnable();
    }

    /** CENTER_POSITION 必须是合法的舵机位置（0~1）。 */
    private static boolean isValidCenter(double position) {
        return position >= 0.0 && position <= 1.0;
    }
}
