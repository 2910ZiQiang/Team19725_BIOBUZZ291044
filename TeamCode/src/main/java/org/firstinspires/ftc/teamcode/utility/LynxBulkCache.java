package org.firstinspires.ftc.teamcode.utility;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Lynx 总线读取的公共配置。
 *
 * <p><b>为什么需要</b>：默认（{@code NONE}）下每读一次电机/舵机/传感器都会单独发一次 I2C 事务。
 * 测试类 OpMode 每帧要读转速、位置、功率、电压等多个量，50 Hz 下就是每秒几百次零散事务，
 * 总线一旦出现重传就会挤压 RC 主循环，表现为 Driver Station 报
 * “Control Hub not currently responding to commands” 直至看起来“整机无响应”。
 *
 * <p>改为 {@code AUTO} 后，每个硬件周期只真正读一次总线，其余读取命中缓存。
 */
public final class LynxBulkCache {

    private LynxBulkCache() {
    }

    /**
     * 为硬件配置中的所有 Lynx 模块启用自动 bulk 缓存。
     *
     * <p>幂等：重复调用不会产生副作用；需在 {@code runOpMode()} 开头、任何读取之前调用一次。
     *
     * @param hardwareMap OpMode 的 hardwareMap
     */
    public static void installAuto(HardwareMap hardwareMap) {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }
}
