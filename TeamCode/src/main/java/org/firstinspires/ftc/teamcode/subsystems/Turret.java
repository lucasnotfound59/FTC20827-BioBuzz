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
 * 切换自瞄与锁车头。INIT 时舵机保持释放。
 *
 * <h3>两种“角度”，不要混淆</h3>
 * <ul>
 * <li><b>舵机位置</b>（0.0 ~ 1.0）：发给舵机的指令。0.5 是舵机行程的正中间。</li>
 * <li><b>云台角度</b>（自瞄方法用的角度）：相对机器人本身，逆时针为正：
 *     0° = 车头，90° = 车左侧，-90°（= 270°）= 车右侧，180° = 车尾。</li>
 * </ul>
 *
 * <h3>自瞄的对应关系</h3>
 * 舵机位置 0.5 对应正车头。1:1 齿轮比下，默认 360° 舵机行程对应云台 -180° 到 +180°。
 * 舵机指令 0.0、0.5、1.0 分别对应 -180°、0°、+180°。两端都指向车尾。
 * 实际指令被限制在舵机中位左右 ±70°（ANGLE_LIMIT_DEGREES），超出的角度截断到边界：
 * 当前反装（中位 = 车尾）下即车尾方向 ±70°，目标落在范围外时云台停在边界处。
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

    // 舵机在 CENTER_POSITION（0.5）时，云台在 turret 角度空间中的朝向（0° = 正车头，逆时针为正）。
    // 当前舵机/齿轮相对设计状态反装了 180°：舵机中位对应车尾 180°，正车头落在行程两端 0.0/1.0。
    // 这个常量就是对“中位朝向”的建模；若日后把舵机盘重装回正（中位 = 车头），把这里改回 0.0。
    private static final double CENTER_ANGLE_DEGREES = 180.0;
    // 云台指令相对舵机中位的最大偏转角：±70°，保护云台机构/线束行程。
    // 当前反装（中位 = 车尾）下即车尾方向 ±70°；装回正（中位 = 车头）后即为车头 ±70°。
    // 限位后指令不会到达行程两端，跨接缝死区（SEAM_MIN_POSITION_STEP）实际上不再触发。
    private static final double ANGLE_LIMIT_DEGREES = 70.0;
    // 直连齿轮比 1:1。
    private static final double SERVO_TO_TURRET_RATIO = 1.0;
    // 舵机在 PWM 500~2500 µs 之间转过的角度（Servo 模式，配合 Axon 编程器的设置）。
    // 默认按 360° 换算，装车后用实际行程校准。
    private static final double SERVO_TRAVEL_DEGREES = 360.0;

    // ---------- 以下参数可以在 Panels 里实时调（重启机器人控制器 App 后恢复为这里的值） ----------

    // 云台在 CENTER_ANGLE_DEGREES 朝向（当前反装下 = 车尾）时的舵机位置。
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
    // 跨接缝死区：0.0 和 1.0 是同一物理方向（当前安装下就是正车头）。目标在正车头附近时，
    // 里程计噪声会让指令在接缝两侧（如 0.001 与 0.999）之间跳，若照常下发，舵机会绕远路
    // 甩一整圈——看起来就是“乱转/随机”。只有“跨越接缝”的指令移动需要超过这个死区才下发，
    // 噪声被忽略，真正大幅越过车头时才转（那一次远路不可避免，是反装安装的固有代价）。
    // 0.02 ≈ 7.2°。车头附近还抖就调大；车头附近跟踪发粘就调小。重装舵机盘（中位=车头，
    // CENTER_ANGLE_DEGREES 改回 0）后接缝回到车尾，本参数基本不再触发。
    public static double SEAM_MIN_POSITION_STEP = 0.02;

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

    /** 将云台转到正车头。turret 角度空间的 0° 恒为正车头，与安装零位无关。 */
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
     * 归一化后的偏移被限制在舵机中位 ±ANGLE_LIMIT_DEGREES（70°），超出部分截断到边界。
     */
    public void setAngleDegrees(double angleDegrees) {
        double centerPosition = CENTER_POSITION;
        double degreesPerServoRange = DEGREES_PER_SERVO_RANGE;
        // 角度或比例不是有限数、比例为非正数，或者 Panels 里把 CENTER_POSITION 调到了 0~1 以外：忽略这次指令。
        if (!Double.isFinite(angleDegrees) || !isValidCenter(centerPosition)
                || !Double.isFinite(degreesPerServoRange) || degreesPerServoRange <= 0.0) {
            return;
        }

        // Preserve both signed endpoints when the caller supplies -180° or +180°.
        double offsetDegrees = (angleDegrees - CENTER_ANGLE_DEGREES) % 360.0;
        if (Math.abs(offsetDegrees) > 180.0) {
            offsetDegrees = AngleUnit.normalizeDegrees(offsetDegrees);
        }
        offsetDegrees = Range.clip(offsetDegrees, -ANGLE_LIMIT_DEGREES, ANGLE_LIMIT_DEGREES);
        double newPosition = Range.clip(centerPosition + offsetDegrees / degreesPerServoRange, 0.0, 1.0);

        // Ignore small changes caused by odometry noise. Servo position is circular (0.0 and 1.0
        // are the same direction), so measure the shortest circular distance; a move that crosses
        // the seam must clear the wider SEAM_MIN_POSITION_STEP or noise near the seam (the robot
        // front with the current 180° mount) would whip the servo the long way around.
        double linearDelta = Math.abs(newPosition - commandedPosition);
        double circularDelta = Math.min(linearDelta, 1.0 - linearDelta);
        boolean crossesSeam = circularDelta < linearDelta;
        double minStep = crossesSeam ? SEAM_MIN_POSITION_STEP : MIN_POSITION_STEP;
        if (Double.isFinite(commandedPosition) && circularDelta < minStep) {
            return;
        }
        moveServo(newPosition);
        // 记下实际命令的云台角度（已经过限制和截断），给遥测用。
        commandedAngleDegrees = CENTER_ANGLE_DEGREES
                + (newPosition - centerPosition) * degreesPerServoRange;
    }

    /**
     * 最近一次命令的云台角度（0° = 车头，范围为中位 ±70°），第一次命令之前是 NaN。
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
