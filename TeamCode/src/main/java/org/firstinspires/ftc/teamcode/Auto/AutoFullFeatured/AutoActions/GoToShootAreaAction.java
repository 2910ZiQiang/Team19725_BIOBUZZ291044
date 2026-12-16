package org.firstinspires.ftc.teamcode.Auto.AutoFullFeatured.AutoActions;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.Parameter.HypParams;
import org.firstinspires.ftc.teamcode.Parameter.TeamColor;
import org.firstinspires.ftc.teamcode.Processors.RobotPosition.RobotPosition;
import org.firstinspires.ftc.teamcode.Controllers.Turret.Turret;
import org.firstinspires.ftc.teamcode.utility.FlywheelPreload;
import org.firstinspires.ftc.teamcode.utility.Geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.utility.HiveRoutePlanner;
import org.firstinspires.ftc.teamcode.utility.Vector2D;

import java.util.List;

/**
 * 抵达指定发射区域内距离机器人最近的点（合并原第一 / 第二发射区域 Action）。
 *
 * <p>目标区域按队伍颜色与区域序号取自 {@link HypParams#ShootFirstAreaRed} /
 * {@link HypParams#ShootFirstAreaBlue} / {@link HypParams#ShootSecondAreaRed} /
 * {@link HypParams#ShootSecondAreaBlue}（{@link ConvexPolygon} 凸多边形）。
 *
 * <p><b>瞄准目标与手动阶段一致</b>：{@code goal} 由调用方传入<b>单个具体球门</b>
 * （如 {@link HypParams#RedAudienceUp}），与
 * {@code Chassis#update(double, double, Pose2d)} 自动瞄准所用目标点完全相同；
 * 预瞄准航向 {@code atan2(goalY-y, goalX-x)} 也与 {@code Chassis#aimOmega} 同一公式。
 * 精确瞄准由后续 {@link AutoAimAction} 完成。
 *
 * <p>构造时以当前融合位姿为起点，调用 {@link ConvexPolygon#NearestVectorFrom}
 * 求出多边形上离机器人最近的点作为目标位置，再用 RoadRunner
 * {@code strafeToLinearHeading} 一次性平移并旋转到位。
 *
 * <p>行驶段由 {@link ShootAreaApproachAction} 驱动（路径三等分点处面向最近 Hive 端点、
 * 检查抬升侧、必要时改道另一发射区域），{@code throughHive} 控制改道时是否走 Hive 正下方。
 *
 * <p>轨迹在构造时刻固化，因此应在入队前、机器人位于目标发射位置附近时再创建本 Action。
 */
public class GoToShootAreaAction implements Action {

    /** 区域序号：第一发射区域 */
    public static final int FIRST = 1;
    /** 区域序号：第二发射区域 */
    public static final int SECOND = 2;

    private final Action trajectoryAction;
    private final Pose2d targetPose;
    private final int areaIndex;
    private final Turret turretBig;      // 非空：到达前 leadSec 秒开始飞轮预载
    private final Turret turretSmall;
    private boolean preloading = false;

    /**
     * @param teamColor 队伍颜色
     * @param areaIndex 发射区域序号：{@link #FIRST} 或 {@link #SECOND}
     * @param goal      预瞄准的单个球门目标点（与手动瞄准传入 Chassis 的目标点一致）
     */
    public GoToShootAreaAction(TeamColor teamColor, int areaIndex, Pose2d goal) {
        this(teamColor, areaIndex, goal, false);
    }

    /**
     * @param teamColor  队伍颜色
     * @param areaIndex  发射区域序号：{@link #FIRST} 或 {@link #SECOND}
     * @param goal       预瞄准的单个球门目标点（与手动瞄准传入 Chassis 的目标点一致）
     * @param throughHive 三等分点处改道另一发射区域时，是否走 Hive 正下方（{@code true}），
     *                    还是沿矩形外侧（{@code false}）。非改道时不影响主路径。
     */
    public GoToShootAreaAction(TeamColor teamColor, int areaIndex, Pose2d goal, boolean throughHive) {
        this(teamColor, areaIndex, goal, throughHive, null, null);
    }

    /**
     * @param turretBig   大炮台；非空时本 Action 在预计到达前 {@link FlywheelPreload#leadSec} 秒
     *                    开始飞轮预载（扳机关闭）
     * @param turretSmall 小炮台；同上
     */
    public GoToShootAreaAction(TeamColor teamColor, int areaIndex, Pose2d goal, boolean throughHive,
                               Turret turretBig, Turret turretSmall) {
        this.turretBig = turretBig;
        this.turretSmall = turretSmall;
        if (areaIndex != FIRST && areaIndex != SECOND) {
            throw new IllegalArgumentException("areaIndex must be FIRST(1) or SECOND(2)");
        }
        this.areaIndex = areaIndex;

        boolean isRed = (teamColor == TeamColor.RED);
        ConvexPolygon shootArea;
        if (areaIndex == FIRST) {
            shootArea = isRed ? HypParams.ShootFirstAreaRed : HypParams.ShootFirstAreaBlue;
        } else {
            shootArea = isRed ? HypParams.ShootSecondAreaRed : HypParams.ShootSecondAreaBlue;
        }

        Pose2d currentPose = RobotPosition.getInstance().getPose2d();

        // ---- 计算多边形上离机器人当前位置最近的点作为目标位置 ----
        Vector2D currentPos = new Vector2D(currentPose.position.x, currentPose.position.y);
        Vector2D nearest = shootArea.NearestVectorFrom(currentPos);
        double targetX = currentPos.getX() + nearest.getX();
        double targetY = currentPos.getY() + nearest.getY();

        // ---- 预瞄准航向：指向具体球门（与 Chassis#aimOmega 同一公式）----
        double heading = Math.atan2(
                goal.position.y - targetY,
                goal.position.x - targetX);

        this.targetPose = new Pose2d(targetX, targetY, heading);
        // 主路径也必须先经 HiveRoutePlanner 规划（末项为终点），否则起点到发射区域的直线
        // 可能穿越 Hive 禁线；绕行/穿行方式由 throughHive 决定。
        List<Pose2d> waypoints = HiveRoutePlanner.waypoints(teamColor, currentPose, targetPose, throughHive);
        // 行驶中在路径两个三等分点处面向最近的 Hive 端点，并据实时球门判断是否在抬升侧，
        // 必要时改道去另一个发射区域（见 ShootAreaApproachAction）
        this.trajectoryAction = new ShootAreaApproachAction(teamColor, currentPose,
                waypoints, areaIndex, throughHive);
    }

    @Override
    public boolean run(@NonNull TelemetryPacket packet) {
        // 即将到达（预计剩余 ≤ leadSec）：提前预载飞轮，抵达后可立即发射
        if (!preloading && FlywheelPreload.shouldStart(targetPose)) {
            preloading = true;
        }
        if (preloading) {
            FlywheelPreload.drive(turretBig);
            FlywheelPreload.drive(turretSmall);
        }
        packet.put("Flywheel preload", preloading);
        packet.put("GoToShootArea", "Driving to shooting area #" + areaIndex);
        packet.put("ShootArea index", areaIndex);
        packet.put("ShootArea x", targetPose.position.x);
        packet.put("ShootArea y", targetPose.position.y);
        packet.put("ShootArea heading(deg)", Math.toDegrees(targetPose.heading.toDouble()));
        return trajectoryAction.run(packet);
    }
}
