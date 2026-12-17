package org.firstinspires.ftc.teamcode.utility;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * 炮台瞄准的纯几何计算（无状态、无硬件、无 Controllers 依赖）。
 *
 * <p>坐标系约定：场坐标系 x 为车体朝 0 弧度时的前进方向、y 为车体左侧；
 * 车体相对坐标系 x 车头、y 车体左侧；heading 逆时针为正。
 *
 * <p>本类只做"位置 → 方位/距离"的换算，不涉及档位选择、滞回、扳机等策略，
 * 因此可被自动瞄准与手动瞄准两条路径共用，避免同一公式多份拷贝。
 */
public final class AimGeometry {

    private AimGeometry() {
    }

    /**
     * 发射器旋转中心地面投影的场坐标。
     *
     * @param pose   车辆位姿
     * @param relPos 旋转中心在车体相对坐标系中的坐标；null 视为原点
     */
    public static Vector2D shooterGroundPos(Pose2d pose, Vector2D relPos) {
        Vector2D rotated = Vector2D.rotate(relPos != null ? relPos : Vector2D.ZERO,
                pose.heading.toDouble());
        return new Vector2D(pose.position.x + rotated.getX(),
                pose.position.y + rotated.getY());
    }

    /** @return 发射器到球门（仅 x/y 有效）的平面水平距离 */
    public static double rangeTo(Vector2D shooterPos, Pose2d goalPose) {
        return Math.hypot(goalPose.position.x - shooterPos.getX(),
                goalPose.position.y - shooterPos.getY());
    }

    /**
     * 从 {@code from} 沿场地朝向 {@code fieldHeading} 射出，到直线 {@code x = lineX} 的距离。
     *
     * <p>用于共同瞄准模式：炮台实际指向与球门前沿（沿 y 轴的直线 {@code x = goal.x}）的交点距离。
     * 例：垂直距离 20 in、指向与前沿夹角 30°（与法线夹角 60°）时结果为 40 in。
     *
     * @return 沿射线的正距离；射线背向该直线或几乎平行（|cos| ≤ 1e-6）时返回 NaN
     */
    public static double rangeAlongRayToX(Vector2D from, double fieldHeading, double lineX) {
        double cos = Math.cos(fieldHeading);
        if (!(Math.abs(cos) > 1e-6)) {
            return Double.NaN;
        }
        double t = (lineX - from.getX()) / cos;
        if (!(t > 0) || !Double.isFinite(t)) {
            return Double.NaN;
        }
        return t;
    }

    /** @return 球门在车体相对坐标系中的方位角，归一化到 (-π, π] */
    public static double bodyYaw(Pose2d pose, Vector2D shooterPos, Pose2d goalPose) {
        return Vector2D.normalizeAngle(
                Math.atan2(goalPose.position.y - shooterPos.getY(),
                        goalPose.position.x - shooterPos.getX())
                        - pose.heading.toDouble());
    }

    /** 单个发射器中心指向球门的车体相对方位角（等价于 {@link #bodyYaw} 的便捷形式） */
    public static double bodyYawToGoal(Pose2d pose, Pose2d goalPose, Vector2D relPos) {
        return bodyYaw(pose, shooterGroundPos(pose, relPos), goalPose);
    }

    /**
     * 两个方位角的劣角平分线。
     *
     * <p>夹角超过 {@code maxSpread} 时单位向量和退化（{@code atan2(0,0)=0} 会把平分线
     * 错当成车头方向），返回 NaN 表示不可解。
     */
    public static double bisectorYaw(double bigYaw, double smallYaw, double maxSpread) {
        if (Math.abs(Vector2D.normalizeAngle(bigYaw - smallYaw)) > maxSpread) {
            return Double.NaN;
        }
        return Math.atan2(Math.sin(bigYaw) + Math.sin(smallYaw),
                Math.cos(bigYaw) + Math.cos(smallYaw));
    }

    /**
     * 单个炮台指向球门两端点连线的角平分线的车体相对方位角（弧度，(-π, π]）。
     *
     * <p>球门两端点为 {@code (goal.x, goal.y ± halfWidth)}。两端点方向夹角为 180°
     * （单位向量和退化）时，取垂直于球门线段且指向 {@code fieldCenter} 所在一侧的方向
     * （法向与 {@code fieldCenter − turretPos} 点积为负则翻转；恰为 0 时保持 +n 兜底）。
     *
     * @param pose       车辆位姿
     * @param turretPos  该炮台旋转中心地面投影的场坐标
     * @param goalPose   球门位姿（仅 position.x / position.y 有效）
     * @param halfWidth  球门半宽（in）
     * @param fieldCenter 场地中心（通常为原点），用于退化时选择半侧
     * @return 车体相对方位角；输入退化（炮台与端点重合等）时返回 NaN
     */
    public static double bisectorToGoalYaw(Pose2d pose, Vector2D turretPos,
                                           Pose2d goalPose, double halfWidth,
                                           Vector2D fieldCenter) {
        if (pose == null || turretPos == null || goalPose == null || fieldCenter == null) {
            return Double.NaN;
        }
        double goalX = goalPose.position.x;
        double goalY = goalPose.position.y;
        Vector2D ePlus = new Vector2D(goalX, goalY + halfWidth);
        Vector2D eMinus = new Vector2D(goalX, goalY - halfWidth);

        double uxPlus = ePlus.getX() - turretPos.getX();
        double uyPlus = ePlus.getY() - turretPos.getY();
        double lenPlus = Math.hypot(uxPlus, uyPlus);
        double uxMinus = eMinus.getX() - turretPos.getX();
        double uyMinus = eMinus.getY() - turretPos.getY();
        double lenMinus = Math.hypot(uxMinus, uyMinus);
        if (!(lenPlus > 1e-9) || !(lenMinus > 1e-9)) {
            return Double.NaN;
        }
        uxPlus /= lenPlus;
        uyPlus /= lenPlus;
        uxMinus /= lenMinus;
        uyMinus /= lenMinus;

        double wx = uxPlus + uxMinus;
        double wy = uyPlus + uyMinus;
        double fieldYaw;
        if (Math.hypot(wx, wy) > 1e-4) {
            fieldYaw = Math.atan2(wy, wx);
        } else {
            // 两端点方向相反（约 180°退化）：取球门线段法向，指向场地中心所在半侧
            double sx = eMinus.getX() - ePlus.getX();
            double sy = eMinus.getY() - ePlus.getY();
            double segLen = Math.hypot(sx, sy);
            if (!(segLen > 1e-9)) {
                return Double.NaN;
            }
            double nx = -sy / segLen;
            double ny = sx / segLen;
            double cx = fieldCenter.getX() - turretPos.getX();
            double cy = fieldCenter.getY() - turretPos.getY();
            if (nx * cx + ny * cy < 0) {
                nx = -nx;
                ny = -ny;
            }
            fieldYaw = Math.atan2(ny, nx);
        }
        return Vector2D.normalizeAngle(fieldYaw - pose.heading.toDouble());
    }

    /**
     * 从 {@code from} 沿场地朝向 {@code fieldHeading} 射出，与直线 {@code x = lineX} 交点的 y 坐标。
     *
     * @return 交点 y；射线背向该直线或几乎平行（与 {@link #rangeAlongRayToX} 同判据）时返回 NaN
     */
    public static double rayHitYAtX(Vector2D from, double fieldHeading, double lineX) {
        double t = rangeAlongRayToX(from, fieldHeading, lineX);
        if (!Double.isFinite(t)) {
            return Double.NaN;
        }
        return from.getY() + t * Math.sin(fieldHeading);
    }

    /**
     * 两条射线 {@code p1 + t1·u(h1)}、{@code p2 + t2·u(h2)} 的交点参数 t1。
     *
     * <p>用于判定两炮口是否在进入球门前相交：平行（{@code |cross| ≤ 1e-9}）或交点
     * 不在两条射线正方向（{@code t1 ≤ 0} 或 {@code t2 ≤ 0}）时返回 NaN，表示"向前不相交"。
     *
     * @return 沿第一条射线的正距离 t1；不相交时 NaN
     */
    public static double rayIntersectionT(Vector2D p1, double h1, Vector2D p2, double h2) {
        double u1x = Math.cos(h1);
        double u1y = Math.sin(h1);
        double u2x = Math.cos(h2);
        double u2y = Math.sin(h2);
        // denom = cross(u1, u2)
        double denom = u1x * u2y - u1y * u2x;
        if (!(Math.abs(denom) > 1e-9)) {
            return Double.NaN;
        }
        double wx = p2.getX() - p1.getX();
        double wy = p2.getY() - p1.getY();
        double t1 = (wx * u2y - wy * u2x) / denom;
        double t2 = (wx * u1y - wy * u1x) / denom;
        if (!(t1 > 0) || !(t2 > 0) || !Double.isFinite(t1)) {
            return Double.NaN;
        }
        return t1;
    }

    /**
     * 双炮口射线是否都命中球门开口（{@code x = goalX} 上 {@code y ∈ goalY ± halfWidth} 的线段），
     * 且两者不在进入球门前相交。
     *
     * <p>任一条射线无法到达该直线（背向/平行）、命中点超出开口，或两条射线的交点在
     * 球门前沿之前（{@code tCross < tA}）时判为不可行。
     *
     * @return 双球几何是否有解
     */
    public static boolean dualBeamFeasible(Vector2D pA, double hA, Vector2D pB, double hB,
                                           double goalX, double goalY, double halfWidth) {
        double tA = rangeAlongRayToX(pA, hA, goalX);
        double tB = rangeAlongRayToX(pB, hB, goalX);
        if (!Double.isFinite(tA) || !Double.isFinite(tB)) {
            return false;
        }
        double yA = pA.getY() + tA * Math.sin(hA);
        double yB = pB.getY() + tB * Math.sin(hB);
        if (!(Math.abs(yA - goalY) <= halfWidth) || !(Math.abs(yB - goalY) <= halfWidth)) {
            return false;
        }
        double tCross = rayIntersectionT(pA, hA, pB, hB);
        return !Double.isFinite(tCross) || !(tCross < tA);
    }
}
