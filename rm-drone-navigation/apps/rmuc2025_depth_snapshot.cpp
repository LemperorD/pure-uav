#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>

#include "rm_drone/sensor/depth_projector.hpp"
#include "rm_drone/sensor/gazebo_depth_source.hpp"

namespace {

using namespace std::chrono_literals;

void saveSnapshot(const char* output) {
    const rm_drone::DepthRange range{0.2, 35.0};
    rm_drone::GazeboDepthConfig config;
    config.depth_topic = "/rmuc2025/observer/depth_image";
    config.camera_info_topic = "/rmuc2025/observer/camera_info";
    config.expected_source_frame = "arena_observer_optical";
    config.range = range;
    rm_drone::GazeboDepthSource source(config);
    if (!source.start()) {
        throw std::runtime_error("could not subscribe to Gazebo camera topics");
    }

    const auto deadline = rm_drone::Clock::now() + 15s;
    auto frame = source.latestFrame();
    while (!frame && rm_drone::Clock::now() < deadline) {
        std::this_thread::sleep_for(50ms);
        frame = source.latestFrame();
    }
    if (!frame) {
        const auto stats = source.statistics();
        std::cerr << "Depth messages: " << stats.messages << ", invalid images: " << stats.invalid_frames << ", invalid calibration: " << stats.invalid_camera_info << '\n';
        throw std::runtime_error("no calibrated depth frame; start the RMUC2025 world");
    }

    const auto projection = rm_drone::DepthProjector(range, 2).project(*frame);
    if (!projection.error.empty()) {
        throw std::runtime_error(projection.error);
    }
    if (projection.cloud.points.empty()) {
        throw std::runtime_error("the depth frame has no valid points");
    }

    std::ofstream csv;
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv.open(output);
    csv << "x_optical_m,y_optical_m,z_optical_m\n";
    for (const auto& point : projection.cloud.points) {
        csv << point.x << ',' << point.y << ',' << point.z << '\n';
    }
    csv.close();

    std::cout << frame->width << 'x' << frame->height << " depth frame; " << projection.cloud.points.size() << " projected points\n"
              << "Saved camera-frame point cloud to " << output << '\n';
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 2 || (argc == 2 && std::string_view(argv[1]) == "--help")) {
        std::cout << "Usage: rmuc2025_depth_snapshot [points.csv]\n";
        return argc > 2 ? 2 : 0;
    }
    try {
        saveSnapshot(argc == 2 ? argv[1] : "rmuc2025-depth.csv");
    } catch (const std::exception& error) {
        std::cerr << "rmuc2025_depth_snapshot: " << error.what() << '\n';
        return 1;
    }
}
