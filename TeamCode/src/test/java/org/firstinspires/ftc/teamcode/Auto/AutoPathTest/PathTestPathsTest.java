package org.firstinspires.ftc.teamcode.Auto.AutoPathTest;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.MecanumKinematics;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.TurnConstraints;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * {@link PathTestPaths} 的纯 JVM 校验（不需要 robot / hardwareMap）。
 *
 * <p>守护四件事：
 * <ol>
 *   <li><b>能构建</b>——每条路径在任意起点（含非零航向）下都能 {@code build()} 成功，
 *       不会踩到 {@code lineToX/lineToY} 的"切线正交"断言，也不会踩到
 *       {@code turn(0)} 的 {@code require(length > 0.0)}；</li>
 *   <li><b>包络合规</b>——采样全部轨迹点，含机身外廓后仍落在
 *       72 × 72 in 的四分之一场地内；</li>
 *   <li><b>闭环</b>——所有分段位移矢量和为零，即路径终点回到起点，便于任意串联；</li>
 *   <li><b>距离不宜过长</b>——单条路径里程不超过 200 in。</li>
 * </ol>
 */
public class PathTestPathsTest {

    /** 复现 {@code MecanumDrive.actionBuilder} 的默认约束，并收集本次构建出的全部轨迹。 */
    private static PathTestPaths.BuilderFactory factory(List<TimeTrajectory> sink) {
        MecanumKinematics kin = new MecanumKinematics(1.0, 1.0);
        MinVelConstraint vel = new MinVelConstraint(Arrays.asList(
                kin.new WheelVelConstraint(60.0),
                new AngularVelConstraint(Math.PI)));
        AccelConstraint accel = new ProfileAccelConstraint(-60.0, 60.0);
        TurnConstraints turn = new TurnConstraints(Math.PI, -Math.PI, Math.PI);

        return beginPose -> new TrajectoryActionBuilder(
                (com.acmerobotics.roadrunner.TimeTurn t) -> p -> false,
                (TimeTrajectory t) -> {
                    sink.add(t);
                    return p -> false;
                },
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                beginPose, 0.0, turn, vel, accel);
    }

    /** 一条路径的构建函数。 */
    private interface PathBuilderFn {
        Action build(PathTestPaths.BuilderFactory f, Pose2d start);
    }

    private static final Pose2d[] STARTS = {
            new Pose2d(0, 0, 0),
            new Pose2d(-30, 25, Math.toRadians(90)),
            new Pose2d(12, -18, Math.toRadians(-135)),
    };

    /** 五条路径的构建函数表。 */
    private static final Object[][] PATHS = {
            {"line", (PathBuilderFn) PathTestPaths::line},
            {"strafe", (PathBuilderFn) PathTestPaths::strafe},
            {"spline", (PathBuilderFn) PathTestPaths::spline},
            {"turn", (PathBuilderFn) PathTestPaths::turn},
            {"combo", (PathBuilderFn) PathTestPaths::combo},
            {"all", (PathBuilderFn) PathTestPaths::all},
    };

    /** 每条路径在任意起点都能构建，且包络在四分之一场地内。 */
    @Test
    public void everyPathBuildsWithinQuarterFieldForAnyStart() {
        for (Object[] row : PATHS) {
            String name = (String) row[0];
            PathBuilderFn fn = (PathBuilderFn) row[1];

            for (Pose2d start : STARTS) {
                List<TimeTrajectory> sink = new ArrayList<>();
                fn.build(factory(sink), start);
                assertFalse(name + " 未产生任何轨迹", sink.isEmpty());

                double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE;
                double minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
                for (TimeTrajectory t : sink) {
                    double len = t.path.length();
                    int n = Math.max(2, (int) Math.ceil(len / 2.0));
                    for (int i = 0; i <= n; i++) {
                        Pose2d p = t.path.get(len * i / n, 1).value();
                        minX = Math.min(minX, p.position.x);
                        maxX = Math.max(maxX, p.position.x);
                        minY = Math.min(minY, p.position.y);
                        maxY = Math.max(maxY, p.position.y);
                    }
                }

                // 含机身外廓后必须落在四分之一场地（72 × 72 in）内
                double w = (maxX - minX) + 2 * PathTestPaths.ROBOT_HALF_IN;
                double h = (maxY - minY) + 2 * PathTestPaths.ROBOT_HALF_IN;
                String msg = name + " @ " + start + " 包络 " + w + " × " + h + " in";
                assertTrue(msg, w <= PathTestPaths.QUARTER_FIELD_IN);
                assertTrue(msg, h <= PathTestPaths.QUARTER_FIELD_IN);
            }
        }
    }

    /**
     * 每条路径都闭环回到起点位置。
     *
     * <p>不依赖分段顺序：分段首尾相接时，所有位移矢量之和为零等价于终点回到起点。
     */
    @Test
    public void everyPathReturnsToStart() {
        for (Object[] row : PATHS) {
            String name = (String) row[0];
            PathBuilderFn fn = (PathBuilderFn) row[1];

            for (Pose2d start : STARTS) {
                List<TimeTrajectory> sink = new ArrayList<>();
                fn.build(factory(sink), start);

                double dx = 0.0;
                double dy = 0.0;
                for (TimeTrajectory t : sink) {
                    double len = t.path.length();
                    Pose2d b = t.path.get(0, 1).value();
                    Pose2d e = t.path.get(len, 1).value();
                    dx += e.position.x - b.position.x;
                    dy += e.position.y - b.position.y;
                }
                assertEquals(name + " 净位移 X", 0.0, dx, 0.5);
                assertEquals(name + " 净位移 Y", 0.0, dy, 0.5);
            }
        }
    }

    /** 包络自检常量本身要自洽。 */
    @Test
    public void envelopeConstantsFitQuarterField() {
        assertTrue(PathTestPaths.fitsQuarterField());
        assertTrue(PathTestPaths.envelopeWidthIn() <= PathTestPaths.QUARTER_FIELD_IN);
        assertTrue(PathTestPaths.envelopeHeightIn() <= PathTestPaths.QUARTER_FIELD_IN);
    }

    /** 路径总里程不宜过长：单条路径不超过 200 in，五条全类型串联不超过 450 in。 */
    @Test
    public void pathLengthsStayShort() {
        for (Object[] row : PATHS) {
            String name = (String) row[0];
            PathBuilderFn fn = (PathBuilderFn) row[1];
            double limit = "all".equals(name) ? 450.0 : 200.0;
            for (Pose2d start : STARTS) {
                List<TimeTrajectory> sink = new ArrayList<>();
                fn.build(factory(sink), start);
                double total = 0;
                for (TimeTrajectory t : sink) {
                    total += t.path.length();
                }
                assertTrue(name + " 里程 " + total + " in 过长", total <= limit);
            }
        }
    }

    /** 起点航向为 0 时不能插入 {@code turnTo(0)}（RR 的 {@code turn(0)} 会抛异常）。 */
    @Test
    public void zeroHeadingStartDoesNotEmitDegenerateTurn() {
        List<TimeTrajectory> sink = new ArrayList<>();
        PathTestPaths.line(factory(sink), new Pose2d(0, 0, 0));
        // 第一条轨迹从起点出发，中间没有 0 度原地转
        assertFalse(sink.isEmpty());
    }
}
