#pragma once
// 任务进程 → 检测进程的 ROI 先验通道。
//
// 任务侧用已知装甲板世界位姿 + 当前机体位姿，把“板中心大概会落在画面哪里”
// 算成一个矩形；检测侧只在这个矩形内跑 YOLO，避免全帧里侧板/塔顶/灯带抢框。
// 同机同构建的父子进程传输，数据很小，非阻塞；检测侧只取最新一帧。
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <type_traits>

namespace pure_uav::app {

struct MissionRoiPacket {
    std::uint32_t version = 1;
    std::uint32_t valid = 0;  // 0 = 本拍没有可用先验，检测应回退全帧
    std::int64_t stamp_ns = 0;  // 发布时刻，CLOCK_MONOTONIC
    std::int32_t x = 0;
    std::int32_t y = 0;
    std::int32_t w = 0;
    std::int32_t h = 0;
};
static_assert(std::is_trivially_copyable_v<MissionRoiPacket>);

inline bool publishMissionRoi(int fd, const MissionRoiPacket& packet) {
    return send(fd, &packet, sizeof(packet), MSG_DONTWAIT | MSG_NOSIGNAL) == sizeof(packet);
}

class MissionRoiReceiver {
  public:
    explicit MissionRoiReceiver(int fd = -1) : fd_(fd) {
    }
    ~MissionRoiReceiver() {
        if (fd_ >= 0) {
            close(fd_);
        }
    }
    MissionRoiReceiver(const MissionRoiReceiver&) = delete;
    MissionRoiReceiver& operator=(const MissionRoiReceiver&) = delete;

    bool latest(MissionRoiPacket& out, std::int64_t now_ns, std::int64_t max_age_ns) {
        if (fd_ < 0) {
            return false;
        }
        bool found = false;
        for (int count = 0; count < 64; ++count) {
            MissionRoiPacket packet{};
            const auto length = recv(fd_, &packet, sizeof(packet), MSG_DONTWAIT | MSG_TRUNC);
            if (length < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (length != sizeof(packet) || packet.version != 1 || packet.stamp_ns <= last_stamp_ns_ || packet.stamp_ns > now_ns || now_ns - packet.stamp_ns > max_age_ns) {
                continue;
            }
            if (packet.valid != 0) {
                if (packet.w <= 0 || packet.h <= 0 || packet.x < 0 || packet.y < 0 || packet.w > 4096 || packet.h > 4096) {
                    continue;
                }
            }
            last_stamp_ns_ = packet.stamp_ns;
            out = packet;
            found = true;
        }
        return found;
    }

  private:
    int fd_ = -1;
    std::int64_t last_stamp_ns_ = 0;
};

class MissionRoiChannel {
  public:
    ~MissionRoiChannel() {
        if (publish_fd_ >= 0) {
            close(publish_fd_);
        }
        if (receive_fd_ >= 0) {
            close(receive_fd_);
        }
    }
    MissionRoiChannel() = default;
    MissionRoiChannel(const MissionRoiChannel&) = delete;
    MissionRoiChannel& operator=(const MissionRoiChannel&) = delete;

    bool open() {
        if (publish_fd_ >= 0) {
            return true;
        }
        int pair[2];
        if (socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, pair) != 0) {
            return false;
        }
        publish_fd_ = pair[0];
        receive_fd_ = pair[1];
        return true;
    }
    int publisherFd() const {
        return publish_fd_;
    }
    int receiverFd() const {
        return receive_fd_;
    }
    bool publish(const MissionRoiPacket& packet) {
        return publish_fd_ >= 0 && publishMissionRoi(publish_fd_, packet);
    }
    // 返回 true 表示拿到一条新鲜包；valid=0 也是有效包（明确要求回退全帧）。
    bool latest(MissionRoiPacket& out, std::int64_t now_ns, std::int64_t max_age_ns) {
        bool found = false;
        for (int count = 0; count < 64; ++count) {
            MissionRoiPacket packet{};
            const auto length = recv(receive_fd_, &packet, sizeof(packet), MSG_DONTWAIT | MSG_TRUNC);
            if (length < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (length != sizeof(packet) || packet.version != 1 || packet.stamp_ns <= last_stamp_ns_ || packet.stamp_ns > now_ns || now_ns - packet.stamp_ns > max_age_ns) {
                continue;
            }
            if (packet.valid != 0) {
                if (packet.w <= 0 || packet.h <= 0 || packet.x < 0 || packet.y < 0 || packet.w > 4096 || packet.h > 4096) {
                    continue;
                }
            }
            last_stamp_ns_ = packet.stamp_ns;
            out = packet;
            found = true;
        }
        return found;
    }

  private:
    int publish_fd_ = -1;
    int receive_fd_ = -1;
    std::int64_t last_stamp_ns_ = 0;
};

}  // namespace pure_uav::app
