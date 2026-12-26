#include "shm_camera_source.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <filesystem>
#include <iterator>
#include <stdexcept>
#include <thread>
#include <utility>

namespace pure_uav {
namespace {
void require(bool condition, const std::string& error) {
    if (!condition) {
        throw std::runtime_error(error);
    }
}
}  // namespace

ShmCameraSource::~ShmCameraSource() {
    stop();
}

bool ShmCameraSource::start(const Config& config, std::string* error) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (accepting_) {
        if (error != nullptr) {
            *error = "VIO camera channel is already started";
        }
        return false;
    }
    reader_.close();
    depth_info_ = {};
    error_.clear();
    last_seq_ = dropped_ = 0;
    discard_before_ns_ = last_frame_ns_ = 0;
    try {
        Config resolved = config;
        if (!resolved.config_dir.empty()) {
            const std::filesystem::path dir(resolved.config_dir);
            cv::FileStorage estimator((dir / resolved.estimator_config).string(), cv::FileStorage::READ);
            require(estimator.isOpened(), "Cannot read VIO estimator configuration");
            std::string chain;
            estimator["relative_config_imucam"] >> chain;
            require(!chain.empty(), "Missing relative_config_imucam in estimator configuration");
            cv::FileStorage calibration((dir / chain).string(), cv::FileStorage::READ);
            require(calibration.isOpened(), "Cannot read VIO camera calibration");
            std::vector<int> resolution;
            calibration["cam0"]["resolution"] >> resolution;
            if (resolution.size() == 2 && resolved.width == 0 && resolved.height == 0) {
                resolved.width = resolution[0];
                resolved.height = resolution[1];
            }
            require(resolution.size() == 2 && resolution[0] == resolved.width && resolution[1] == resolved.height, "VIO width/height do not match calibrated cam0.resolution");
            // 标定占位值保护：fx/fy 必须有限且 > 0。未填标定时直接拒绝启动，
            // 避免拿全 0 内参跑出一条"看起来正常"的错误轨迹。
            const auto checkIntrinsics = [&](const char* cam) {
                const cv::FileNode node = calibration[cam]["intrinsics"];
                if (node.empty()) {
                    require(std::string(cam) != "cam0", "VIO calibration is missing cam0.intrinsics");
                    return;
                }
                std::vector<double> k;
                node >> k;
                require(k.size() == 4U, std::string("VIO calibration ") + cam + ".intrinsics must have 4 values");
                require(std::isfinite(k[0]) && std::isfinite(k[1]) && k[0] > 0.0 && k[1] > 0.0,
                        std::string("VIO calibration ") + cam + " has non-positive focal length; fill '" + chain +
                            "' from the stereo_imu calibration before running");
            };
            checkIntrinsics("cam0");
            checkIntrinsics("cam1");
            // IMU 标定同样不能是占位 0：噪声密度/随机游走为 0 会让滤波器的
            // Q 矩阵失效（表现为"不收敛但也不报错"），所以一并拒绝启动。
            std::string imu_chain;
            estimator["relative_config_imu"] >> imu_chain;
            require(!imu_chain.empty(), "Missing relative_config_imu in estimator configuration");
            cv::FileStorage imu_calib((dir / imu_chain).string(), cv::FileStorage::READ);
            require(imu_calib.isOpened(), "Cannot read VIO IMU calibration: " + imu_chain);
            for (const char* key : {"gyroscope_noise_density", "accelerometer_noise_density", "gyroscope_random_walk", "accelerometer_random_walk"}) {
                double value = 0.0;
                imu_calib["imu0"][key] >> value;
                require(std::isfinite(value) && value > 0.0,
                        std::string("VIO IMU calibration imu0.") + key + " must be > 0; fill '" + imu_chain + "' from the Allan calibration before running");
            }
        }
        require(resolved.width > 0 && resolved.height > 0 && resolved.fps > 0 && resolved.timeout_ms >= 0, "Invalid VIO camera dimensions, fps or timeout");
        std::string why;
        if (!reader_.open(resolved.channel, camera::ChannelType::vio, resolved.timeout_ms, &why)) {
            throw std::runtime_error(why);
        }
        require(!reader_.closing() && reader_.writerAlive(), "camera_server is stopped or its heartbeat has expired");
        const auto& stream = reader_.streamMeta();
        require(stream.width == static_cast<uint32_t>(resolved.width) && stream.height == static_cast<uint32_t>(resolved.height) && stream.fps == static_cast<uint32_t>(resolved.fps), "camera_server resolution/fps differ from VIO expectations; check the service camera.yaml and VIO calibration");
        VioDepthInfo depth;
        if (stream.has_depth != 0u) {
            depth.fx = stream.fx;
            depth.fy = stream.fy;
            depth.cx = stream.cx;
            depth.cy = stream.cy;
            depth.width = static_cast<int>(stream.depth_width);
            depth.height = static_cast<int>(stream.depth_height);
            std::copy(std::begin(stream.R_c2d), std::end(stream.R_c2d), depth.R_c2d);
            for (int i = 0; i < 3; ++i) {
                depth.t_c2d_m[i] = stream.t_mm[i] * 1e-3;
            }
        }
        require(!resolved.use_depth || ((stream.has_depth != 0u) && depth.valid()), "Depth requested but camera_server depth calibration is unavailable or invalid");
        if (!resolved.right_channel.empty()) {
            std::string right_why;
            if (!right_reader_.open(resolved.right_channel, camera::ChannelType::vio, resolved.timeout_ms, &right_why)) {
                throw std::runtime_error("right camera channel: " + right_why);
            }
            const auto& right_stream = right_reader_.streamMeta();
            require(right_stream.width == stream.width && right_stream.height == stream.height && right_stream.fps == stream.fps, "stereo right channel resolution/fps differ from left");
            require(!right_reader_.closing() && right_reader_.writerAlive(), "camera_server right channel is stopped or its heartbeat has expired");
            stereo_ = true;
        }
        depth_info_ = depth;
        config_ = resolved;
        session_ = reader_.session();
        generation_ = reader_.generation();
        accepting_ = true;
        if (error != nullptr) {
            error->clear();
        }
        return true;
    } catch (const std::exception& e) {
        reader_.close();
        right_reader_.close();
        stereo_ = false;
        failLocked(std::string("VIO camera channel: ") + e.what());
        if (error != nullptr) {
            *error = error_;
        }
        return false;
    }
}

void ShmCameraSource::failLocked(const std::string& error) const {
    error_ = error;
    accepting_ = false;
}

bool ShmCameraSource::aliveLocked() const {
    if (!accepting_) {
        return false;
    }
    if (reader_.closing() || !reader_.writerAlive()) {
        failLocked("camera_server stopped or camera frames timed out; restart the VIO consumer after the server");
    } else if (reader_.session() != session_ || reader_.generation() != generation_) {
        failLocked("camera_server session/generation changed; restart the VIO consumer to reinitialize its timebase");
    }
    return accepting_;
}

void ShmCameraSource::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        accepting_ = false;
        reader_.close();
        right_reader_.close();
        stereo_ = false;
        payload_.clear();
        right_payload_.clear();
    }
    cv_.notify_all();
}

bool ShmCameraSource::pop(VioFrame& out, int timeout_ms) {
    using namespace std::chrono;
    const auto deadline = steady_clock::now() + milliseconds(std::max(0, timeout_ms));
    std::unique_lock<std::mutex> lock(mutex_);
    while (aliveLocked()) {
        camera::FrameMeta meta;
        uint64_t session = 0;
        uint64_t generation = 0;
        const bool has_embedded_imu = reader_.streamMeta().has_imu != 0U;
        const bool got_frame = has_embedded_imu ? reader_.readNext(meta, payload_, session, generation)
                                                : reader_.readLatest(meta, payload_, session, generation);
        if (got_frame) {
            if (session != session_ || generation != generation_ || !aliveLocked()) {
                failLocked("camera_server session/generation changed while reading a frame");
                return false;
            }
            if (last_seq_ > 0 && meta.seq > last_seq_ + 1) {
                dropped_ += meta.seq - last_seq_ - 1;
            }
            last_seq_ = meta.seq;
            const uint64_t gray_bytes = static_cast<uint64_t>(config_.width) * config_.height;
            const uint64_t depth_bytes = static_cast<uint64_t>(depth_info_.width) * depth_info_.height * sizeof(uint16_t);
            const uint64_t right_bytes = static_cast<uint64_t>(config_.width) * config_.height;
            const uint64_t imu_bytes = meta.imu_bytes;
            const bool has_stereo = (meta.flags & camera::kFrameHasStereo) != 0U;
            const bool has_imu = (meta.flags & camera::kFrameHasImu) != 0U;
            if (meta.width != static_cast<uint32_t>(config_.width) || meta.height != static_cast<uint32_t>(config_.height) || meta.gray_bytes != gray_bytes || meta.color_bytes != 0 || meta.host_ns <= 0 ||
                meta.right_bytes != (has_stereo ? right_bytes : 0U) || has_stereo != (reader_.streamMeta().has_stereo != 0U) || imu_bytes % sizeof(CameraImuSample) != 0U ||
                imu_bytes > camera::kMaxImuSamplesPerFrame * sizeof(CameraImuSample) || has_imu != (imu_bytes != 0U) ||
                (meta.depth_bytes != 0 && ((reader_.streamMeta().has_depth == 0u) || !depth_info_.valid() || meta.depth_bytes != depth_bytes || ((meta.flags & camera::kFrameHasDepth) == 0u)))) {
                failLocked("Malformed camera_server VIO frame dimensions, lengths, stereo, IMU or depth metadata");
                return false;
            }
            if (meta.host_ns < discard_before_ns_) {
                ++dropped_;
            } else {
                try {
                    VioFrame frame;
                    uint8_t* cursor = payload_.data();
                    frame.gray = cv::Mat(config_.height, config_.width, CV_8UC1, cursor).clone();
                    cursor += meta.gray_bytes;
                    if (has_stereo) {
                        frame.gray_right = cv::Mat(config_.height, config_.width, CV_8UC1, cursor).clone();
                        cursor += meta.right_bytes;
                    }
                    if (imu_bytes != 0) {
                        frame.imu.resize(imu_bytes / sizeof(CameraImuSample));
                        std::memcpy(frame.imu.data(), cursor, imu_bytes);
                        cursor += imu_bytes;
                    }
                    if (config_.use_depth && meta.depth_bytes != 0) {
                        frame.depth_mm = cv::Mat(depth_info_.height, depth_info_.width, CV_16UC1, cursor).clone();
                    }
                    frame.exposure_mid_us = meta.exposure_mid_us;
                    frame.host_ns = meta.host_ns;
                    frame.device_us = meta.device_us;
                    frame.depth_device_us = meta.depth_device_us;
                    frame.system_us = meta.sys_us;
                    if (stereo_ && !readRightLocked(meta, frame.gray_right)) {
                        // 配不上就整帧丢弃：宁可少一帧，也不拿错帧喂双目。
                        ++stereo_missed_;
                        ++dropped_;
                    } else {
                        last_frame_ns_ = frame.host_ns;
                        out = std::move(frame);
                        return true;
                    }
                } catch (const std::exception& e) {
                    failLocked(std::string("Camera frame copy: ") + e.what());
                    return false;
                }
            }
        }
        if (steady_clock::now() >= deadline) {
            break;
        }
        cv_.wait_until(lock, std::min(deadline, steady_clock::now() + milliseconds(1)));
    }
    return false;
}

bool ShmCameraSource::readRightLocked(const camera::FrameMeta& left, cv::Mat& gray_right) {
    using namespace std::chrono;
    const auto deadline = steady_clock::now() + milliseconds(20);
    camera::FrameMeta meta;
    for (;;) {
        uint64_t session = 0;
        uint64_t generation = 0;
        if (right_reader_.readLatest(meta, right_payload_, session, generation)) {
            if (meta.seq == left.seq) {
                const uint64_t gray_bytes = static_cast<uint64_t>(config_.width) * config_.height;
                if (meta.width != static_cast<uint32_t>(config_.width) || meta.height != static_cast<uint32_t>(config_.height) || meta.gray_bytes != gray_bytes) {
                    failLocked("Malformed stereo right frame dimensions or lengths");
                    return false;
                }
                gray_right = cv::Mat(config_.height, config_.width, CV_8UC1, right_payload_.data()).clone();
                return true;
            }
            if (meta.seq > left.seq) {
                return false;  // 右目已越过该帧，配对失败
            }
        }
        if (steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(milliseconds(1));
    }
}

bool ShmCameraSource::cameraImu() const {
    return streamMeta().has_imu != 0U;
}

void ShmCameraSource::discardBefore(int64_t stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    discard_before_ns_ = std::max(discard_before_ns_, stamp);
}
camera::StreamMeta ShmCameraSource::streamMeta() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return accepting_ ? reader_.streamMeta() : camera::StreamMeta{};
}

VioDepthInfo ShmCameraSource::depthInfo() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return depth_info_;
}
bool ShmCameraSource::running() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aliveLocked();
}
uint64_t ShmCameraSource::dropped() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}
int64_t ShmCameraSource::lastFrameHostNs() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_frame_ns_;
}
std::string ShmCameraSource::lastError() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return error_;
}
}  // namespace pure_uav
