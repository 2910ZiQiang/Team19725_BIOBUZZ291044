

package org.firstinspires.ftc.teamcode.OpModes;

import org.firstinspires.ftc.teamcode.utility.LynxBulkCache;

import android.graphics.Bitmap;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RoadRunner.Drawing;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Locale;
import java.util.Random;

/**
 * Dashboard 试点 OpMode：不访问任何硬件，只产生模拟数据。
 *
 * <p>这个 OpMode 用来验证：</p>
 * <ul>
 *   <li>遥控器数据如何主动发到 FTC Dashboard（{@link FtcDashboard#sendTelemetryPacket}）；</li>
 *   <li>Field 视图：每帧随机移动的机器人位姿画在官方 144x144 场地上
 *       （{@link TelemetryPacket} 默认会带上 decode 场地底图）；</li>
 *   <li>Camera 视图：每 5 帧生成一张黑白随机噪点图，经
 *       {@link FtcDashboard#sendImage(Bitmap)} 以 JPEG 推给 Dashboard；</li>
 *   <li>Test 预设里的七张 1000 ms 曲线（x/y/z/a/b/c/o，其中 o 故意不发送）。</li>
 * </ul>
 *
 * <p>使用方式：在 Driver Station / Dashboard 的 OpMode 列表中选择
 * “DashTest (20 FPS)”，Init 后 Start；然后在 Dashboard 右上角选择 “Test” 预设。</p>
 */
@TeleOp(name = "DashTest (20 FPS)", group = "Test")
public class DashboardTestOpMode extends LinearOpMode {

    /** 20 FPS = 50 ms 一帧。 */
    private static final long FRAME_PERIOD_NS = 50_000_000L;

    private static final double MAX_RANDOM_VALUE = 100.0;

    /** 场地是 144x144 英寸（原点在中心），机器人半径 9，留一点边距。 */
    private static final double FIELD_HALF = 62.0;

    /** 每帧随机游走的最大位移（英寸）。 */
    private static final double MAX_STEP = 8.0;

    /** 场地轨迹最多保留多少个位姿。 */
    private static final int TRAIL_MAX = 50;

    /** 模拟摄像头分辨率与刷新频率（每 5 帧一张 = 4 FPS）。 */
    private static final int CAMERA_WIDTH = 160;
    private static final int CAMERA_HEIGHT = 120;
    private static final int CAMERA_EVERY_FRAMES = 5;

    @Override
    public void runOpMode() {
        LynxBulkCache.installAuto(hardwareMap);
        telemetry.addLine("DashTest: random telemetry at 20 FPS, no hardware output");
        telemetry.update();

        waitForStart();

        final FtcDashboard dashboard = FtcDashboard.getInstance();
        final Random random = new Random();

        // 模拟机器人位姿：随机游走（Field 视图用）。
        double poseX = 0.0;
        double poseY = 0.0;
        final Deque<Pose2d> trail = new ArrayDeque<>();

        final long startNs = System.nanoTime();
        long nextFrameNs = startNs;
        long frameCount = 0;

        while (opModeIsActive()) {
            final long nowNs = System.nanoTime();
            final double runtimeSec = (nowNs - startNs) / 1e9;

            // 每帧的随机内容；x/y/z 是 Dashboard “Test” 预设画图用的变量。
            // 注意：o 故意不发送（曲线应保持 0），用来验证缺失变量置零。
            final double x = random.nextDouble() * MAX_RANDOM_VALUE;
            final double y = random.nextDouble() * MAX_RANDOM_VALUE;
            final double z = random.nextDouble() * MAX_RANDOM_VALUE;
            final int a = random.nextInt(1000);
            final int b = random.nextInt(1000);
            final int c = random.nextInt(1000);

            final TelemetryPacket packet = new TelemetryPacket();
            packet.put("x", format(x, 2));
            packet.put("y", format(y, 2));
            packet.put("z", format(z, 2));
            packet.put("a", a);
            packet.put("b", b);
            packet.put("c", c);
            packet.put("runtime_s", format(runtimeSec, 3));
            packet.put("frame", frameCount);
            packet.addLine(
                    String.format(
                            Locale.US,
                            "frame=%d  runtime=%.3fs  x=%.2f  y=%.2f  z=%.2f",
                            frameCount,
                            runtimeSec,
                            x,
                            y,
                            z));

            // ---- Field 视图：随机游走的位姿，画在官方场地图上 ----
            poseX += (random.nextDouble() * 2.0 - 1.0) * MAX_STEP;
            poseY += (random.nextDouble() * 2.0 - 1.0) * MAX_STEP;
            poseX = clamp(poseX, -FIELD_HALF, FIELD_HALF);
            poseY = clamp(poseY, -FIELD_HALF, FIELD_HALF);

            final Pose2d pose = new Pose2d(poseX, poseY, random.nextDouble() * 2.0 * Math.PI);
            trail.addLast(pose);
            while (trail.size() > TRAIL_MAX) {
                trail.removeFirst();
            }
            drawField(packet.fieldOverlay(), trail, pose);
            packet.put("pose_x", format(poseX, 1));
            packet.put("pose_y", format(poseY, 1));

            // ---- Camera 视图：黑白随机噪点图（约 4 FPS） ----
            if (frameCount % CAMERA_EVERY_FRAMES == 0) {
                sendNoiseImage(dashboard, random);
            }

            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("frame", frameCount);
            telemetry.addData("runtime_s", format(runtimeSec, 3));
            telemetry.addData("x", format(x, 2));
            telemetry.addData("y", format(y, 2));
            telemetry.addData("z", format(z, 2));
            telemetry.addData("pose", String.format(Locale.US, "(%.1f, %.1f)", poseX, poseY));
            telemetry.update();

            frameCount++;

            // 绝对时间对齐：下一帧时间 = 上一帧目标时间 + 50 ms。
            nextFrameNs += FRAME_PERIOD_NS;
            final long afterNs = System.nanoTime();

            // 如果单帧实际耗时超过一帧周期，重新对齐，避免连续补帧式的突发。
            if (afterNs - nextFrameNs > FRAME_PERIOD_NS) {
                nextFrameNs = afterNs;
            }

            final long sleepNs = nextFrameNs - afterNs;
            if (sleepNs > 0) {
                try {
                    Thread.sleep(sleepNs / 1_000_000L, (int) (sleepNs % 1_000_000L));
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    return;
                }
            }
        }
    }

    /**
     * 在 packet 的 fieldOverlay 上画：随机游走轨迹 + 当前机器人位姿。
     *
     * <p>注意：{@code new TelemetryPacket()} 默认会把 decode 场地底图放进
     * {@code packet.field()}；FieldView 只在同一包的 fieldOverlay 非空时才会
     * 渲染 {@code field()} 的底图，所以“画了东西”同时也就把地图带出来了。</p>
     */
    private static void drawField(Canvas overlay, Deque<Pose2d> trail, Pose2d pose) {
        overlay.setStroke("#F44336");
        overlay.setStrokeWidth(2);

        final int n = trail.size();
        if (n > 1) {
            final double[] xs = new double[n];
            final double[] ys = new double[n];
            int i = 0;
            for (Pose2d p : trail) {
                xs[i] = p.position.x;
                ys[i] = p.position.y;
                i++;
            }
            overlay.strokePolyline(xs, ys);
        }

        // 复用队伍现有的 Drawing.drawRobot（圆圈 + 朝向箭头）
        overlay.setStroke("#3F51B5");
        Drawing.drawRobot(overlay, pose);
    }

    /**
     * 生成一张黑白随机噪点的 Bitmap 并推给 Dashboard 的 Camera 视图。
     *
     * <p>{@code sendImage} 内部会同步把它压成 JPEG（base64）再广播；压缩完成后
     * 才能回收 bitmap，所以这里立刻 recycle 是安全的。</p>
     */
    private static void sendNoiseImage(FtcDashboard dashboard, Random random) {
        final int[] pixels = new int[CAMERA_WIDTH * CAMERA_HEIGHT];
        for (int i = 0; i < pixels.length; i++) {
            pixels[i] = random.nextBoolean() ? 0xFF000000 : 0xFFFFFFFF;
        }

        final Bitmap bitmap =
                Bitmap.createBitmap(CAMERA_WIDTH, CAMERA_HEIGHT, Bitmap.Config.ARGB_8888);
        bitmap.setPixels(pixels, 0, CAMERA_WIDTH, 0, 0, CAMERA_WIDTH, CAMERA_HEIGHT);
        dashboard.sendImage(bitmap);
        bitmap.recycle();
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /** 固定小数位格式化，避免 Locale 差异产生逗号小数点。 */
    private static String format(double value, int decimals) {
        return String.format(Locale.US, "%." + decimals + "f", value);
    }
}
