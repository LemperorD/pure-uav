#include "camera_config.hpp"

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <utility>

namespace pure_uav::camera {
namespace fs = std::filesystem;

std::string locateCameraConfig(const std::string& path) {
    const fs::path requested(path);
    if (requested.empty() || requested.is_absolute() || fs::exists(requested)) return path;
    std::error_code error;
    auto executable = fs::read_symlink("/proc/self/exe", error);
    if (!error) {
        for (auto dir = executable.parent_path(); !dir.empty(); dir = dir.parent_path()) {
            const auto candidate = dir / requested;
            if (fs::exists(candidate)) return candidate.string();
            if (dir == dir.root_path()) break;
        }
    }
    return path;
}

bool loadCaptureConfig(const YAML::Node& root, CaptureConfig& out, std::string& error) {
    const auto fail = [&](const std::string& why) {
        error = "camera.yaml: " + why;
        return false;
    };
    try {
        const auto camera = root["camera"];
        if (!camera.IsMap()) return fail("missing 'camera' section");
        CaptureConfig config;
        config.width = camera["width"].as<int>();
        config.height = camera["height"].as<int>();
        config.fps = camera["fps"].as<int>();
        config.use_depth = camera["use_depth"].as<bool>();
        const std::string backend = camera["backend"] ? camera["backend"].as<std::string>() : "orbbec";
        // UVC 后端：width/height 是 V4L2 原始拼接流尺寸（4000x1200），
        // 消费端（VIO/检测）拿到的是裁剪后的视图尺寸，用 view_width/view_height 表达。
        // 视图尺寸必须等于 VIO 标定链里 cam0.resolution。
        if (camera["view_width"] && camera["view_height"]) {
            config.width = camera["view_width"].as<int>();
            config.height = camera["view_height"].as<int>();
        }
        if (config.width < 320 || config.width > 4096 || config.height < 240 || config.height > 2160 || config.fps < 1 || config.fps > 120) {
            return fail("camera resolution/fps out of range");
        }
        const auto channels = root["channels"];
        if (!channels || !channels["ready_timeout_ms"]) return fail("missing channels.ready_timeout_ms");
        config.ready_timeout_ms = channels["ready_timeout_ms"].as<int>();
        if (config.ready_timeout_ms < 0 || config.ready_timeout_ms > 60000) return fail("channels.ready_timeout_ms must be in [0, 60000]");

        const auto profile = camera["vio_config_dir"].as<std::string>();
        if (profile.empty()) return fail("camera.vio_config_dir must not be empty");
        const auto dir = fs::weakly_canonical(locateCameraConfig(profile));
        const auto estimator_path = (dir / "estimator_config.yaml").string();
        cv::FileStorage estimator(estimator_path, cv::FileStorage::READ);
        if (!estimator.isOpened()) return fail("cannot read " + estimator_path);
        const auto chain = static_cast<std::string>(estimator["relative_config_imucam"]);
        if (chain.empty()) return fail("missing relative_config_imucam in " + estimator_path);
        config.vio_config_dir = dir.string();
        const auto vio_cam_path = (dir / chain).string();
        config.color_calibration_path = vio_cam_path;
        bool has_separate_color_calib = false;
        if (camera["range_color_calibration_path"]) {
            const auto range_cal = camera["range_color_calibration_path"].as<std::string>();
            if (!range_cal.empty()) {
                config.color_calibration_path = fs::weakly_canonical(locateCameraConfig(range_cal)).string();
                has_separate_color_calib = true;
            }
        }
        // 校验 VIO cam0 与独立彩色标定（如 RealSense D435i 的红外双目与 RGB 为不同镜头）：
        // 两者均须与配置的分辨率匹配；config.color 保存供制导反投影与测距使用的彩色相机内参。
        if (config.use_depth || backend == "uvc" || backend == "realsense" || has_separate_color_calib) {
            std::string why;
            if (has_separate_color_calib) {
                RangeCameraModel vio_cam0;
                if (!loadRangeColorCalibration(vio_cam_path, config.width, config.height, vio_cam0, &why)) {
                    return fail("VIO 标定校验失败: " + why);
                }
            }
            if (!loadRangeColorCalibration(config.color_calibration_path, config.width, config.height, config.color, &why)) return fail(why);
        }

        out = std::move(config);
        error.clear();
        return true;
    } catch (const std::exception& exception) {
        return fail(exception.what());
    }
}

bool loadCaptureConfig(const std::string& path, CaptureConfig& out, std::string& error) {
    try {
        return loadCaptureConfig(YAML::LoadFile(locateCameraConfig(path)), out, error);
    } catch (const YAML::Exception& exception) {
        error = "读取相机配置失败: " + path + ": " + exception.what();
        return false;
    }
}

}  // namespace pure_uav::camera
