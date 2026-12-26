// =============================================================================
//  test_guidance.cpp —— 真机 AR0234 双目 VIO + 装甲板安全靠近测试入口
//
//  与 main 共用同一套单进程机载栈（飞控串口 + camera_server + OpenVINS VIO
//  + detect_rt + 任务控制），区别只在真机测试默认参数：
//    1. 默认强制 --mission；
//    2. mission 配置默认取 config/test_guidance.yaml（默认 engage_mode: safe_approach，
//       起飞 → 视觉搜索锁定装甲板 → 沿视线缓慢靠近到板前安全距离悬停 → 返航降落，不撞板）；
//    3. 制导参数默认取 config/test_guidance_guidance.yaml；
//    4. VIO 默认静止初始化（--static-init），地面保持静止即可完成初始化，无需晃机；
//    5. 检测开启时默认自动以 --color-max-hz 10 启动 camera_server，不改动纯 VIO 的 camera.yaml。
//
//  显式传入命令行参数时一律以命令行为准（例如 --no-send / --ignore-battery / --dynamic-init）。
// =============================================================================

#include <cstdio>
#include <exception>

#include "startup/app_options.hpp"

#ifdef PURE_APP_HAS_VIO
#include "abstract_factory.hpp"
#include "runtime/uav_application.hpp"
#endif

using namespace pure_uav::app;

int main(int argc, char** argv) {
    // 经 run_test_guidance.sh 管道接 tee 时保持行缓冲，避免 [STATUS]/[VISION] 卡在 4KB 缓冲里。
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    AppOptions options;
    try {
        options = parseAppOptions(argc, argv);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 2;
    }
    if (options.help) {
        printAppUsage(argv[0]);
        return 0;
    }

    // 只覆盖“没显式指定”的默认值，命令行永远优先。
    options.mission = true;
    if (options.mission_config == "config/mission.yaml") {
        options.mission_config = "config/test_guidance.yaml";
    }
    if (options.guidance == "config/onboard-guidance.yaml") {
        options.guidance = "config/test_guidance_guidance.yaml";
    }
    if (!options.static_init.has_value()) {
        options.static_init = true;
    }
    if (!options.ignore_battery.has_value()) {
        options.ignore_battery = true;
    }
    if (options.color_max_hz < 0 && !options.no_detection) {
        options.color_max_hz = 10;
    }

#ifdef PURE_APP_HAS_VIO
    try {
        UavApplication app(options);
        auto factory = app.prepare();
        if (!factory) {
            return app.result();
        }

        auto vio = factory->createVIOFactory()->createVIO();
        auto guidance = factory->createGuidanceFactory()->createGuidance();
        auto detector = options.no_detection ? nullptr : factory->createDetectorFactory()->createDetector();

        app.init(vio, guidance, detector);
        return app.run();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "[TEST_GUIDANCE] 异常退出：%s\n", error.what());
        return 1;
    }
#else
    std::fprintf(stderr, "[TEST_GUIDANCE] 当前构建未启用 VIO：缺少实时 VIO 依赖（pure_vio_runtime 目标）。\n");
    return 1;
#endif
}
