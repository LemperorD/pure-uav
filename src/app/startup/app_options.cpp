#include "startup/app_options.hpp"

#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace pure_uav::app {

void printAppUsage(const char* name) {
    std::printf(
        "用法: %s [选项]\n"
        "连接 PX4、启动 camera_server 并运行 VIO，按固定节拍发布位姿；Ctrl-C 停止。\n"
        "飞控心跳就绪后启动检测子进程；--mission 显式启用主任务。\n"
        "  --config FILE         应用调度配置（默认 config/app.yaml）\n"
        "  --vio-config FILE     VIO 运行配置（默认由 app.yaml 指向 config/vio.yaml）\n"
        "  --check-config        校验并打印实际配置后退出，不打开设备\n"
        "  --driver-config FILE  通信配置（默认 config/driver.yaml）\n"
        "  --camera-config FILE  相机服务与在线 VIO 共用配置（默认 config/camera.yaml）\n"
        "  --external-camera    只连接已运行的 camera_server，不启动或停止它\n"
        "  --shm-vio NAME        camera_server 的 VIO 通道（默认 /pure_uav_camera_vio）\n"
        "  --shm-timeout-ms N    临时覆盖 camera.yaml 的就绪超时\n"
        "  --no-send             检查照跑，禁止发送位姿、任务指令和飞控动作请求\n"
        "  --no-vio-odometry     只禁止向 PX4 发送 VIO ODOMETRY，任务指令仍正常发送（仿真用）\n"
        "  --vio-yaw-only        只把 VIO 姿态/yaw 给 PX4，位置/速度置 NaN（仿真用）\n"
        "  --mission             启用任务：定位就绪后自检、起飞、搜索、撞板和返航\n"
        "  --mission-config FILE 任务参数（默认 config/mission.yaml）\n"
        "  --strike-contact-file FILE  仿真撞击事件文件（epoch 毫秒，由 Gazebo contact 监视器写入）\n"
        "  --guidance-config FILE 制导律/loop 参数（默认 config/onboard-guidance.yaml）\n"
        "  --camera-calibration FILE 相机安装外参（默认 config/guidance-camera.yaml）\n"
        "  --preflight-config FILE 任务自检阈值（默认 config/preflight.yaml）\n"
        "  --detect-bin FILE     检测子程序路径（默认与 main 同目录的 detect_rt）\n"
        "  --detection-config FILE  传给检测子进程的 --config 路径\n"
        "  --detect-arg ARG      可重复，原样传给检测子进程的运行参数\n"
        "  --no-detection        不拉起检测子进程，保留相机服务和 VIO\n"
        "  --static, --static-init 覆盖 vio.yaml 开启静止初始化（地面静止起飞）\n"
        "  --dynamic-init        覆盖 vio.yaml 使用动态初始化\n"
        "  --color-max-hz N      覆盖 camera_server 彩色通道限频（0..60，检测时默认 10）\n"
        "  --ignore-battery      跳过电量百分比检查（仍检查电压有效；test_guidance 默认开启）\n"
        "  --check-battery       显式恢复电量百分比检查\n"
        "  --serial DEV          临时覆盖飞控串口设备\n"
        "  --baud N              临时覆盖飞控串口波特率\n"
        "  -h, --help            查看帮助\n"
        "  --blackbox 为后续黑匣子预留；SIGUSR1 请求任务返航。\n",
        name);
}

AppOptions parseAppOptions(int argc, char** argv) {
    AppOptions options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            options.help = true;
            return options;
        }
        if (arg == "--mission") {
            options.mission = true;
            continue;
        }
        if (arg == "--check-config") {
            options.check_config = true;
            continue;
        }
        if (arg == "--no-detection") {
            options.no_detection = true;
            continue;
        }
        if (arg == "--external-camera") {
            options.external_camera = true;
            continue;
        }
        if (arg == "--strike-contact-file") {
            if (++i == argc) {
                throw std::invalid_argument(arg + " 缺少参数值");
            }
            options.strike_contact_file = argv[i];
            continue;
        }
        if (arg == "--detect-arg") {
            if (++i == argc) {
                throw std::invalid_argument(arg + " 缺少参数值");
            }
            options.detect_args.emplace_back(argv[i]);
            continue;
        }
        if (arg == "--no-send") {
            options.no_send = true;
            continue;
        }
        if (arg == "--no-vio-odometry") {
            options.no_vio_odometry = true;
            continue;
        }
        if (arg == "--vio-yaw-only") {
            options.vio_yaw_only = true;
            continue;
        }
        if (arg == "--ignore-battery") {
            options.ignore_battery = true;
            continue;
        }
        if (arg == "--check-battery") {
            options.ignore_battery = false;
            continue;
        }
        if (arg == "--static" || arg == "--static-init") {
            options.static_init = true;
            continue;
        }
        if (arg == "--dynamic-init") {
            options.static_init = false;
            continue;
        }
        if (arg == "--color-max-hz") {
            if (++i == argc) {
                throw std::invalid_argument(arg + " 缺少参数值");
            }
            size_t used = 0;
            options.color_max_hz = std::stoi(argv[i], &used);
            if (used != std::strlen(argv[i]) || options.color_max_hz < 0 || options.color_max_hz > 60) {
                throw std::invalid_argument("--color-max-hz 只接受 0..60");
            }
            continue;
        }
        if (arg == "--baud") {
            if (++i == argc) {
                throw std::invalid_argument(arg + " 缺少参数值");
            }
            size_t used = 0;
            options.baud_override = std::stoi(argv[i], &used);
            if (used != std::strlen(argv[i]) || options.baud_override <= 0) {
                throw std::invalid_argument("--baud 必须是正整数");
            }
            continue;
        }
        if (arg == "--shm-timeout-ms") {
            if (++i == argc) {
                throw std::invalid_argument(arg + " 缺少参数值");
            }
            size_t used = 0;
            options.shm_timeout_ms = std::stoi(argv[i], &used);
            if (used != std::strlen(argv[i]) || options.shm_timeout_ms < 0 || options.shm_timeout_ms > 60000) {
                throw std::invalid_argument("--shm-timeout-ms 只接受 0..60000");
            }
            continue;
        }
        std::string* value = nullptr;
        if (arg == "--config") {
            value = &options.config;
        } else if (arg == "--mission-config") {
            value = &options.mission_config;
        } else if (arg == "--vio-config") {
            value = &options.vio_config_path;
        } else if (arg == "--driver-config") {
            value = &options.driver_config_path;
        } else if (arg == "--serial") {
            value = &options.serial_override;
        } else if (arg == "--camera-config") {
            value = &options.camera_config;
        } else if (arg == "--shm-vio") {
            value = &options.shm_vio;
        } else if (arg == "--guidance-config") {
            value = &options.guidance;
        } else if (arg == "--camera-calibration") {
            value = &options.camera_calibration;
        } else if (arg == "--preflight-config") {
            value = &options.preflight_config;
        } else if (arg == "--detect-bin") {
            value = &options.detect_bin;
        } else if (arg == "--detection-config") {
            value = &options.detection_config;
        } else if (arg == "--blackbox") {
            value = &options.blackbox;
        } else {
            throw std::invalid_argument("未知参数：" + arg);
        }
        if (++i == argc) {
            throw std::invalid_argument(arg + " 缺少参数值");
        }
        *value = argv[i];
    }
    return options;
}

}  // namespace pure_uav::app
