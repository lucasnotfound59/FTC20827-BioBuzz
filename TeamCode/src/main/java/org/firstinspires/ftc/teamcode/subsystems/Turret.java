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
 *     AUTO 结束后 30 秒内开 TeleOp，会先保持 AUTO 最后的自瞄位置。</li>
 * <li><b>自瞄</b>：AUTO 和 TeleOp 全程 {@link #aimAt} 按里程计坐标跟踪本联盟的 cell，
 *     没有任何手动覆盖；位姿无效时保持上一次指令。</li>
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
 * 舵机位置 = CENTER_POSITION + 云台偏移角 / DEGREES_PER_SERVO_RANGE，
 * 默认 360° / 1.8 = 200°，即舵机位置从 0 走到 1，云台转 200°，±90° 对应舵机 0.5 ± 0.45。
 * DEGREES_PER_SERVO_RANGE 可在 Panels 实时调：方向对但角度成比例偏大/偏小时，
 * 新值 = 当前值 × 命令角度 / 实际角度。
 *
 * <h3>两个方向都能转，且只走最短路径</h3>
 * 角度换算对正负完全对称：目标在左（正角）就往左（逆时针）转，目标在右就往右转，
 * 没有任何只允许单向旋转的逻辑。若实测发现给左边的目标云台却往右走，是舵机方向
 * 标定反了：翻 {@link #REVERSED} 并重新 INIT，不要去改换算公式。
 *
 * <h3>停稳后不抖动（指令死区）</h3>
 * 底盘停转后里程计仍会有微小噪声，算出的指令角会在零点几度内来回抖，如果每个循环都
 * 给舵机发新位置，云台就会一直微动、停不下来。{@link #MIN_POSITION_STEP} 是指令死区：
 * 目标位置和上一次指令相差小于它时不重复发指令。真正的大角度移动（含缓慢跟踪）远超
 * 死区，不受影响。
 *
 * <h3>反馈闭环微调（找到精度点）</h3>
 * 开环换算的齿隙、舵机死区和行程误差会让云台差零点几度到几度不到位。目标停稳后，
 * 用舵机第四根反馈线实测当前位置，与指令位置的误差按 {@link #TRIM_KP} 积分成一个小
 * 修正量叠加到开环目标上（限幅 ±{@link #TRIM_MAX}），把云台真正压到指令点——逆时针、
 * 顺时针同样生效。误差和修正都用“发给 SDK 的舵机位置”作单位，与 REVERSED 无关；没接
 * 反馈或 VOLTS_* 没标定时自动退回纯开环。目标大幅移动时修正清零，停稳后重新学，
 * 避免把别处学的修正带到新位置。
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
    // 反馈电压标定用的两个舵机位置（两端各留 0.05，避免顶到机械极限）。
    private static final double MIN_POSITION = 0.05;
    private static final double MAX_POSITION = 0.95;

    // ---------- 以下参数可以在 Panels 里实时调（重启机器人控制器 App 后恢复为这里的值） ----------

    // 云台正对车头时的舵机位置。之前用 lockTurret() + 物理对中校准为 0.5。
    // 只能在 0.45~0.55 之间微调：超出后有一侧转不到 90°（代码会截断）。
    public static double CENTER_POSITION = 0.5;
    // 舵机位置从 0 到 1 云台转过的角度 = 舵机全行程 / 齿轮比（360° / 1.8 = 200°）。
    // 自瞄方向正确但角度成比例偏大/偏小时在 Panels 调：新值 = 当前值 × 命令角度 / 实际角度。
    // setAngleDegrees/hold 每次都读，Panels 改完立即生效；非正数或 NaN 时忽略角度指令。
    public static double DEGREES_PER_SERVO_RANGE = SERVO_TRAVEL_DEGREES / SERVO_TO_TURRET_RATIO;
    // 舵机方向。false：舵机位置变大时云台逆时针转（往车左侧）。
    // 实测给一个左边的目标，如果云台往右转，就改成 true。只在构造时读取，改完要重新 INIT。
    public static boolean REVERSED = true;
    // 防甩动区：目标在车尾附近这么多度以内时（左右两边都够不到），云台保持在当前所在的那一侧极限，
    // 不会因为航向的微小抖动在 +90° 和 -90° 之间来回甩 180°。0 = 关闭；最大 90，不影响能瞄到的角度。
    public static double REAR_HYSTERESIS_DEG = 30.0;
    // 指令死区：目标舵机位置和上一次指令相差小于这个值时不重复发指令（见 setAngleDegrees）。
    // 0.002 ≈ 云台 0.4°（按 200° 量程）。底盘停转后若云台还在微微抖动，调大；瞄缓慢移动
    // 的目标跟不上时调小。两个方向对称，不影响大角度跟踪（顺时针、逆时针都转得到）。
    public static double MIN_POSITION_STEP = 0.002;
    // 反馈线闭环微调：开环换算的齿隙/死区/行程误差靠它真正转到位（逆时针、顺时针都生效），
    // 标定量在 Panels 里调零点几度时它负责最后“找到精度点”。true 且 VOLTS_* 标定有效时
    // 启用；false 退回纯开环。只在目标停稳后修正，目标大幅移动时清零重学。
    public static boolean FEEDBACK_TRIM_ENABLED = true;
    // 每次循环把误差（指令位置 - 反馈实测位置）的这么多比例积分进修正量。越大收敛越快，越容易抖。
    public static double TRIM_KP = 0.5;
    // 修正量的上限（舵机位置单位，0.03 ≈ 云台 6°），防故障时修正漂太远。
    public static double TRIM_MAX = 0.03;
    // 误差死区：指令与实测相差小于这个值就认为已经到位，不再修正。
    public static double TRIM_DEADBAND = 0.003;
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
    // 自瞄不会改它；它只决定 START 到第一次自瞄指令之间云台的保持位置。
    private double heldPosition = Double.NaN;
    // 最近一次命令的云台角度（不是测量值）。第一次命令之前是 NaN。
    private double commandedAngleDegrees = Double.NaN;
    // 最近一次发给舵机的位置指令（不是测量值）。第一次命令之前是 NaN。
    private double commandedPosition = Double.NaN;
    // 上一轮的开环目标位置（不含微调），判断“目标在动”用。第一次命令之前是 NaN。
    private double lastBasePosition = Double.NaN;
    // 反馈闭环微调量（舵机位置单位）。目标大幅移动时清零，停稳后重新学。
    private double trimCorrection = 0.0;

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
            // 手摆/交接的位置和之前自瞄学到的微调不属于同一状态，清零重学。
            trimCorrection = 0.0;
            lastBasePosition = Double.NaN;
            // 换算成云台角度，给遥测和防甩动逻辑用（假设 CENTER_POSITION 正对车头）。
            commandedAngleDegrees = CENTER_ANGLE_DEGREES
                    + (position - CENTER_POSITION) * DEGREES_PER_SERVO_RANGE;
        }
    }

    public String getHoldStatus() {
        return Double.isFinite(heldPosition) ? "holding " + heldPosition : "released - no valid position";
    }

    // ==================== 自瞄 ====================

    /** 转到车头（舵机 CENTER_POSITION）。不再绑定任何按键，留作物理对中校准（见类注释）。 */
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
     * 任意角度都可以传，会先换算到 -180°~180°，再限制在 -90°~+90° 以内。不改家位置。
     */
    public void setAngleDegrees(double angleDegrees) {
        double centerPosition = CENTER_POSITION;
        double degreesPerServoRange = DEGREES_PER_SERVO_RANGE;
        // 角度或比例不是有限数、比例为非正数，或者 Panels 里把 CENTER_POSITION 调到了 0~1 以外：忽略这次指令。
        if (!Double.isFinite(angleDegrees) || !isValidCenter(centerPosition)
                || !Double.isFinite(degreesPerServoRange) || degreesPerServoRange <= 0.0) {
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
        // 第 4 步：云台角度 → 舵机位置的开环基准。偏移角 / 200° 就是舵机位置要偏离中位多少；
        // 再保证最终位置不超出 0~1（CENTER_POSITION 偏离 0.5 时，有一侧会被截断）。
        double offset = Range.clip(limitedOffsetDegrees / degreesPerServoRange,
                -centerPosition, 1.0 - centerPosition);
        double basePosition = centerPosition + offset;

        // 第 5 步：反馈线闭环微调。开环换算有齿隙/死区/行程误差，目标停稳后按反馈线实测
        // 位置逐步修正，让云台真正到达指令点；逆时针和顺时针完全对称。没接反馈或没标定
        // 时自动跳过（退回纯开环）。“目标在动”用上一轮的开环基准判断（不能和
        // commandedPosition 比——那里面含微调，会把刚学的微调当成移动又清零，来回抖）；
        // 目标大动时不修正并清零旧修正，别处学的修正不一定适用于新位置，停稳后重新学。
        if (!Double.isFinite(lastBasePosition)) {
            // 还没有可比较的上一轮目标（刚构造/刚交接）：这轮只发开环指令。
        } else if (Math.abs(basePosition - lastBasePosition) >= MIN_POSITION_STEP) {
            trimCorrection = 0.0;
        } else {
            updateTrimFromFeedback();
        }
        lastBasePosition = basePosition;
        double newPosition = Range.clip(basePosition + trimCorrection, 0.0, 1.0);

        // 第 6 步：指令死区。底盘停转后里程计噪声会让指令角在小范围内来回抖，每次都发
        // 新位置云台就会一直微动、停不下来。变化小于死区时保持上一次指令不动。
        if (Double.isFinite(commandedPosition)
                && Math.abs(newPosition - commandedPosition) < MIN_POSITION_STEP) {
            return;
        }
        moveServo(newPosition);
        // 记下实际命令的云台角度（已经过限制、截断和微调），给遥测和防甩动逻辑用。
        commandedAngleDegrees = CENTER_ANGLE_DEGREES
                + (newPosition - centerPosition) * degreesPerServoRange;
    }

    // 停稳后读反馈线，把“指令位置 - 实测位置”的误差按 TRIM_KP 积分进 trimCorrection
    // （限幅 ±TRIM_MAX，误差小于 TRIM_DEADBAND 时不动）。误差和修正都用“发给 SDK 的舵机
    // 位置”作单位，标定也是按这个位置记的，所以与 REVERSED 方向无关。没接反馈、没标定
    // 或读数超出标定区间时不动作。
    private void updateTrimFromFeedback() {
        if (!FEEDBACK_TRIM_ENABLED || feedback == null || !Double.isFinite(commandedPosition)) {
            return;
        }
        double measured = positionFromVolts(feedbackVolts());
        if (!Double.isFinite(measured)) {
            return;
        }
        double error = commandedPosition - measured;
        if (Math.abs(error) <= TRIM_DEADBAND) {
            return;
        }
        trimCorrection = Range.clip(trimCorrection + TRIM_KP * error, -TRIM_MAX, TRIM_MAX);
    }

    /**
     * 最近一次命令的云台角度（0° = 车头，-90°~+90°），第一次命令之前是 NaN。
     * 这是命令值不是测量值，遥测 "Turret angle command (deg)" 显示的就是它。
     */
    public double getCommandedAngleDegrees() {
        return commandedAngleDegrees;
    }

    /** 最近一次发给舵机的位置指令（0~1），第一次命令之前是 NaN。命令值不是测量值。 */
    public double getCommandedPosition() {
        return commandedPosition;
    }

    /** 反馈闭环微调量（舵机位置单位，±TRIM_MAX），目标大动后清零、停稳后重学。 */
    public double getTrimCorrection() {
        return trimCorrection;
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
