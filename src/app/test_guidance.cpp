// =============================================================================
//  test_guidance.cpp —— 制导撞板专项测试入口
//
//  与 main 共用同一套机载栈（相机 → detect_rt → 目标通道 → 制导环 → PX4），
//  区别只在默认配置：
//    1. 默认强制 --mission；
//    2. mission 配置默认取 config/test_guidance.yaml（起飞→检测→制导→撞一次→返航→降落）；
//    3. 制导参数默认取 config/test_guidance_guidance.yaml（冻结时间/距离、a_max 等）。
//
//  显式传入 --mission-config / --guidance 时以命令行参数为准，便于 A/B。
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
