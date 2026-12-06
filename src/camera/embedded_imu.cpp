#include "embedded_imu.hpp"

#include <array>
#include <cmath>
#include <cstring>

namespace pure_uav {
namespace {

constexpr int kStripRows = 96;          // 8x8 色块行数 -> 载荷 192 字节
constexpr int kBlocksPerRow = 20;       // 同步头 2 + 2 字节 + 同步尾 2
constexpr int kBlockSize = 8;
constexpr int kPayloadBytes = kStripRows * 2;
constexpr int kSamplesPerFrame = 11;
constexpr uint16_t kMagic = 0x101BU;
constexpr double kGravity = 9.80665;
constexpr double kAccelLsbPerG = 8192.0;      // ICM-42688-P ±4 g
constexpr double kGyroLsbPerDps = 32.768;     // ICM-42688-P ±1000 dps
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

bool fail(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

// 取 8x8 色块中心 4x4 的平均亮度判断亮/暗，避免边缘压缩噪声。
bool blockIsBright(const cv::Mat& gray, int column, int row) {
    const int x0 = column * kBlockSize + 2;
    const int y0 = row * kBlockSize + 2;
    int sum = 0;
    for (int dy = 0; dy < 4; ++dy) {
        const auto* line = gray.ptr<uint8_t>(y0 + dy);
        for (int dx = 0; dx < 4; ++dx) {
            sum += line[x0 + dx];
        }
    }
    return sum > 127 * 16;
}

uint16_t readBe16(const uint8_t* data) {
    return static_cast<uint16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
}

uint32_t readBe32(const uint8_t* data) {
    return (static_cast<uint32_t>(data[0]) << 24) | (static_cast<uint32_t>(data[1]) << 16) | (static_cast<uint32_t>(data[2]) << 8) | static_cast<uint32_t>(data[3]);
}

int16_t readBeI16(const uint8_t* data) {
    return static_cast<int16_t>(readBe16(data));
}

}  // namespace

bool decodeEmbeddedImuStrip(const cv::Mat& gray_full, int strip_width, EmbeddedImuFrame& out, std::string* error) {
    out = {};
    if (gray_full.empty() || gray_full.type() != CV_8UC1) {
        return fail(error, "embedded IMU strip: gray frame must be CV_8UC1");
    }
    if (strip_width < kBlocksPerRow * kBlockSize || strip_width % kBlockSize != 0) {
        return fail(error, "embedded IMU strip: strip width must be a positive multiple of 8 covering 20 blocks");
    }
    if (gray_full.cols < strip_width || gray_full.rows < kStripRows * kBlockSize) {
        return fail(error, "embedded IMU strip: frame is smaller than the data strip region");
    }

    std::array<uint8_t, kPayloadBytes> payload{};
    for (int row = 0; row < kStripRows; ++row) {
        if (!blockIsBright(gray_full, 0, row) || !blockIsBright(gray_full, 1, row) || !blockIsBright(gray_full, kBlocksPerRow - 2, row) ||
            !blockIsBright(gray_full, kBlocksPerRow - 1, row)) {
            return fail(error, "embedded IMU strip: sync blocks are not lit");
        }
        for (int byte = 0; byte < 2; ++byte) {
            uint8_t value = 0;
            for (int bit = 0; bit < 8; ++bit) {
                if (blockIsBright(gray_full, 2 + byte * 8 + bit, row)) {
                    value = static_cast<uint8_t>(value | (1U << bit));
                }
            }
            payload[static_cast<size_t>(row) * 2U + static_cast<size_t>(byte)] = value;
        }
    }

    EmbeddedImuFrame frame;
    frame.magic = readBe16(payload.data());
    if (frame.magic != kMagic) {
        return fail(error, "embedded IMU strip: header magic mismatch");
    }
    frame.t_soe_us = readBe32(payload.data() + 8);
    frame.t_eoe_us = readBe32(payload.data() + 12);
    frame.samples.reserve(kSamplesPerFrame);
    for (int index = 0; index < kSamplesPerFrame; ++index) {
        const uint8_t* base = payload.data() + 16 + index * 16;
        CameraImuSample sample;
        sample.device_us = static_cast<int64_t>(readBe32(base));
        sample.ax = static_cast<float>(static_cast<double>(readBeI16(base + 4)) / kAccelLsbPerG * kGravity);
        sample.ay = static_cast<float>(static_cast<double>(readBeI16(base + 6)) / kAccelLsbPerG * kGravity);
        sample.az = static_cast<float>(static_cast<double>(readBeI16(base + 8)) / kAccelLsbPerG * kGravity);
        sample.gx = static_cast<float>(static_cast<double>(readBeI16(base + 10)) / kGyroLsbPerDps * kDegToRad);
        sample.gy = static_cast<float>(static_cast<double>(readBeI16(base + 12)) / kGyroLsbPerDps * kDegToRad);
        sample.gz = static_cast<float>(static_cast<double>(readBeI16(base + 14)) / kGyroLsbPerDps * kDegToRad);
        frame.samples.push_back(sample);
    }
    frame.valid = true;
    out = std::move(frame);
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

}  // namespace pure_uav
