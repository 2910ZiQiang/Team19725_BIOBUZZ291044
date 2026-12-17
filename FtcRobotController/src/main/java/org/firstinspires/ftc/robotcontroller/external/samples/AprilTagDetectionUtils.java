package org.firstinspires.ftc.robotcontroller.external.samples;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * SDK 12 起 {@link AprilTagDetection} 变为抽象基类：
 * 单个标签的 id / metadata / center / decisionMargin 等字段移到 {@link AprilTagSingleDetection}，
 * 多标签簇的结果为 {@code AprilTagClusterDetection}。
 *
 * <p>本工具把 {@code getDetections()} 的混合结果过滤成只含单个标签的列表，
 * 供示例程序沿用原有“逐标签”的写法。
 */
final class AprilTagDetectionUtils {

    private AprilTagDetectionUtils() {
    }

    static List<AprilTagSingleDetection> singleDetections(List<AprilTagDetection> detections) {
        List<AprilTagSingleDetection> singles = new ArrayList<>();
        if (detections == null) {
            return singles;
        }
        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagSingleDetection) {
                singles.add((AprilTagSingleDetection) d);
            }
        }
        return singles;
    }
}
