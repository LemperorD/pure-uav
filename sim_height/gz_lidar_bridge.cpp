// Bridges Gazebo Sim 7 downward 1D lidar and ground-truth pose to UDP.
//
// Outputs:
//   1) --range-port (default 14542): 8-byte little-endian pure-uav RMLD packet
//      [uint32 magic 'R''M''L''D', float32 range_m] -> directly compatible with
//      pure-uav Communicator::distanceLoop() and sim_height controllers.
//   2) --state-port (default 14543): compact JSON telemetry with ground-truth
//      ENU pose (x, y, z, roll, pitch, yaw) + raw lidar range_m + sim time.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

namespace {

std::atomic<bool> g_running{true};

void handleSignal(int) {
    g_running.store(false);
}

struct TruthPose {
    bool valid = false;
    double sim_t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double vz = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    double wx = 0.0;  // body FLU angular velocity rad/s
    double wy = 0.0;
    double wz = 0.0;
};

void quatToRpy(double w, double x, double y, double z, double& roll, double& pitch, double& yaw) {
    const double sinr_cosp = 2.0 * (w * x + y * z);
    const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0 * (w * y - z * x);
    if (std::abs(sinp) >= 1.0) {
        pitch = std::copysign(M_PI / 2.0, sinp);
    } else {
        pitch = std::asin(sinp);
    }

    const double siny_cosp = 2.0 * (w * z + x * y);
    const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
}

double steadySec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

}  // namespace

int main(int argc, char** argv) {
    std::string world = "height_arena";
    std::string model = "x500_0";
    std::string contact_topic = "";
    std::string host = "127.0.0.1";
    int range_port = 14542;
    int state_port = 14543;
    bool quiet = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--world" && i + 1 < argc) {
            world = argv[++i];
        } else if (arg == "--model" && i + 1 < argc) {
            model = argv[++i];
        } else if (arg == "--contact-topic" && i + 1 < argc) {
            contact_topic = argv[++i];
        } else if (arg == "--host" && i + 1 < argc) {
            host = argv[++i];
        } else if (arg == "--range-port" && i + 1 < argc) {
            range_port = std::atoi(argv[++i]);
        } else if (arg == "--state-port" && i + 1 < argc) {
            state_port = std::atoi(argv[++i]);
        } else if (arg == "--quiet") {
            quiet = true;
        }
    }

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        std::perror("socket");
        return 1;
    }

    sockaddr_in range_addr{};
    range_addr.sin_family = AF_INET;
    range_addr.sin_port = htons(static_cast<uint16_t>(range_port));
    ::inet_pton(AF_INET, host.c_str(), &range_addr.sin_addr);

    sockaddr_in state_addr{};
    state_addr.sin_family = AF_INET;
    state_addr.sin_port = htons(static_cast<uint16_t>(state_port));
    ::inet_pton(AF_INET, host.c_str(), &state_addr.sin_addr);

    std::mutex truth_mtx;
    TruthPose truth{};
    std::atomic<uint64_t> scan_count{0};
    std::atomic<uint64_t> pose_count{0};
    std::atomic<uint64_t> contact_hits{0};
    std::mutex contact_mtx;
    double last_contact_sim_t = -1.0;
    double hit_x = 0.0, hit_y = 0.0, hit_z = 0.0;

    gz::transport::Node node;

    const std::string pose_topic = "/world/" + world + "/pose/info";
    const std::string imu_topic =
        "/world/" + world + "/model/" + model + "/link/base_link/sensor/imu_sensor/imu";
    const std::string scan_topic =
        "/world/" + world + "/model/" + model + "/link/lidar_down_link/sensor/lidar_down/scan";

    std::function<void(const gz::msgs::Contacts&)> onContacts = [&](const gz::msgs::Contacts& msg) {
        if (msg.contact_size() <= 0) return;
        const double ct = static_cast<double>(msg.header().stamp().sec()) +
                          static_cast<double>(msg.header().stamp().nsec()) * 1e-9;
        TruthPose snap{};
        {
            std::lock_guard<std::mutex> lk(truth_mtx);
            snap = truth;
        }
        bool is_new_episode = false;
        {
            std::lock_guard<std::mutex> lk(contact_mtx);
            if (last_contact_sim_t < 0.0 || (ct - last_contact_sim_t) > 0.35) {
                is_new_episode = true;
            }
            last_contact_sim_t = ct;
            hit_x = snap.x;
            hit_y = snap.y;
            hit_z = snap.z;
        }
        if (is_new_episode) {
            const uint64_t h = contact_hits.fetch_add(1) + 1;
            std::printf("[CONTACT] PHYSICAL HIT #%llu on armor plate! t=%.3fs drone_truth=(%.3f, %.3f, %.3f)\n",
                        static_cast<unsigned long long>(h), ct, snap.x, snap.y, snap.z);
            std::fflush(stdout);
        }
    };

    std::function<void(const gz::msgs::IMU&)> onImu = [&](const gz::msgs::IMU& msg) {
        std::lock_guard<std::mutex> lk(truth_mtx);
        truth.wx = msg.angular_velocity().x();
        truth.wy = msg.angular_velocity().y();
        truth.wz = msg.angular_velocity().z();
    };

    std::function<void(const gz::msgs::Pose_V&)> onPose = [&](const gz::msgs::Pose_V& msg) {
        for (int i = 0; i < msg.pose_size(); ++i) {
            const auto& p = msg.pose(i);
            if (p.name() == model) {
                const double t_now = static_cast<double>(msg.header().stamp().sec()) +
                                     static_cast<double>(msg.header().stamp().nsec()) * 1e-9;
                const double nx = p.position().x();
                const double ny = p.position().y();
                const double nz = p.position().z();
                double rr = 0.0, pp = 0.0, yy = 0.0;
                quatToRpy(p.orientation().w(), p.orientation().x(), p.orientation().y(),
                          p.orientation().z(), rr, pp, yy);
                std::lock_guard<std::mutex> lk(truth_mtx);
                if (truth.valid) {
                    const double dt = t_now - truth.sim_t;
                    if (dt > 1e-4 && dt < 0.2) {
                        const double alpha = 0.35;
                        truth.vx = (1.0 - alpha) * truth.vx + alpha * (nx - truth.x) / dt;
                        truth.vy = (1.0 - alpha) * truth.vy + alpha * (ny - truth.y) / dt;
                        truth.vz = (1.0 - alpha) * truth.vz + alpha * (nz - truth.z) / dt;
                    }
                }
                truth.valid = true;
                truth.sim_t = t_now;
                truth.x = nx;
                truth.y = ny;
                truth.z = nz;
                truth.roll = rr;
                truth.pitch = pp;
                truth.yaw = yy;
                pose_count.fetch_add(1);
                break;
            }
        }
    };

    std::function<void(const gz::msgs::LaserScan&)> onScan = [&](const gz::msgs::LaserScan& msg) {
        std::vector<float> valid_ranges;
        valid_ranges.reserve(static_cast<size_t>(msg.ranges_size()));
        const double rmin = std::max(0.02, msg.range_min());
        const double rmax = (msg.range_max() > rmin) ? msg.range_max() : 15.0;
        for (int i = 0; i < msg.ranges_size(); ++i) {
            const double v = msg.ranges(i);
            if (std::isfinite(v) && v >= rmin && v <= rmax) {
                valid_ranges.push_back(static_cast<float>(v));
            }
        }

        const bool range_ok = !valid_ranges.empty();
        float range_m = -1.0f;
        if (range_ok) {
            std::sort(valid_ranges.begin(), valid_ranges.end());
            range_m = valid_ranges[valid_ranges.size() / 2];

            // 1) Send pure-uav native 8-byte RMLD packet.
            uint8_t pkt[8];
            pkt[0] = 'R';
            pkt[1] = 'M';
            pkt[2] = 'L';
            pkt[3] = 'D';
            std::memcpy(pkt + 4, &range_m, sizeof(float));
            ::sendto(sock, pkt, sizeof(pkt), 0, reinterpret_cast<const sockaddr*>(&range_addr),
                     sizeof(range_addr));
        }

        const double scan_sim_t = static_cast<double>(msg.header().stamp().sec()) +
                                  static_cast<double>(msg.header().stamp().nsec()) * 1e-9;

        TruthPose snap{};
        {
            std::lock_guard<std::mutex> lk(truth_mtx);
            snap = truth;
        }

        double c_t = -1.0, cx = 0.0, cy = 0.0, cz = 0.0;
        {
            std::lock_guard<std::mutex> lk(contact_mtx);
            c_t = last_contact_sim_t;
            cx = hit_x;
            cy = hit_y;
            cz = hit_z;
        }
        // 2) Send JSON state packet (ground-truth pose, velocity, gyro, lidar + contact).
        char json_buf[768];
        const int n = std::snprintf(
            json_buf, sizeof(json_buf),
            "{\"sim_t\":%.4f,\"range_ok\":%s,\"range_m\":%.4f,"
            "\"truth_ok\":%s,\"x\":%.4f,\"y\":%.4f,\"z\":%.4f,"
            "\"vx\":%.4f,\"vy\":%.4f,\"vz\":%.4f,"
            "\"roll\":%.5f,\"pitch\":%.5f,\"yaw\":%.5f,"
            "\"wx\":%.5f,\"wy\":%.5f,\"wz\":%.5f,"
            "\"contact_hits\":%llu,\"contact_t\":%.4f,\"hit_x\":%.4f,\"hit_y\":%.4f,\"hit_z\":%.4f}",
            scan_sim_t, range_ok ? "true" : "false", range_m,
            snap.valid ? "true" : "false", snap.x, snap.y, snap.z,
            snap.vx, snap.vy, snap.vz,
            snap.roll, snap.pitch, snap.yaw,
            snap.wx, snap.wy, snap.wz,
            static_cast<unsigned long long>(contact_hits.load()), c_t, cx, cy, cz);
        if (n > 0) {
            ::sendto(sock, json_buf, static_cast<size_t>(n), 0,
                     reinterpret_cast<const sockaddr*>(&state_addr), sizeof(state_addr));
        }

        const uint64_t cnt = scan_count.fetch_add(1) + 1;
        if (!quiet && (cnt == 1 || cnt % 100 == 0)) {
            std::printf("[gz_lidar_bridge] scans=%llu poses=%llu hits=%llu t=%.2f range=%.3fm truth=(%.2f,%.2f,%.2f)\n",
                        static_cast<unsigned long long>(cnt),
                        static_cast<unsigned long long>(pose_count.load()),
                        static_cast<unsigned long long>(contact_hits.load()),
                        scan_sim_t, range_m, snap.x, snap.y, snap.z);
            std::fflush(stdout);
        }
    };

    if (!node.Subscribe(pose_topic, onPose)) {
        std::fprintf(stderr, "[gz_lidar_bridge] Failed to subscribe %s\n", pose_topic.c_str());
        ::close(sock);
        return 1;
    }
    node.Subscribe(imu_topic, onImu);
    if (!contact_topic.empty()) {
        if (!node.Subscribe(contact_topic, onContacts)) {
            std::fprintf(stderr, "[gz_lidar_bridge] Failed to subscribe contact %s\n", contact_topic.c_str());
        } else {
            std::printf("[gz_lidar_bridge] Contact monitor: %s\n", contact_topic.c_str());
        }
    }
    if (!node.Subscribe(scan_topic, onScan)) {
        std::fprintf(stderr, "[gz_lidar_bridge] Failed to subscribe %s\n", scan_topic.c_str());
        ::close(sock);
        return 1;
    }

    std::printf("[gz_lidar_bridge] Subscribed:\n  scan: %s\n  pose: %s\n"
                "  RMLD UDP -> %s:%d\n  JSON UDP -> %s:%d\n",
                scan_topic.c_str(), pose_topic.c_str(),
                host.c_str(), range_port, host.c_str(), state_port);
    std::fflush(stdout);

    const double t0 = steadySec();
    bool warned = false;
    while (g_running.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (!warned && scan_count.load() == 0 && steadySec() - t0 > 5.0) {
            std::printf("[gz_lidar_bridge] Waiting for %s ...\n", scan_topic.c_str());
            std::fflush(stdout);
            warned = true;
        }
    }

    ::close(sock);
    return 0;
}
