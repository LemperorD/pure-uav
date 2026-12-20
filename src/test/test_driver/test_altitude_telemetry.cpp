#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>

#include "communicator.hpp"
#include "pty_test_helpers.hpp"

using namespace wire_test;

namespace {
void sendAltitude(int fd, uint64_t time_usec, float altitude_local) {
    mavlink_message_t message{};
    // bottom_clearance 故意填 NaN：高度读取必须只依赖 altitude_local，不能依赖 terrain estimator。
    mavlink_msg_altitude_pack(9, 42, &message, time_usec, 1.0F, 2.0F, altitude_local, altitude_local, 5.0F, std::numeric_limits<float>::quiet_NaN());
    send(fd, message);
}

void sendDistance(int fd, uint32_t time_boot_ms, uint16_t current_distance_cm, uint8_t orientation) {
    mavlink_message_t message{};
    const float quaternion[4] = {1.0F, 0.0F, 0.0F, 0.0F};
    mavlink_msg_distance_sensor_pack(9, 42, &message, time_boot_ms, 2, 2000, current_distance_cm, 0, 0, orientation, 0, 0.0F, 0.0F, quaternion, 100);
    send(fd, message);
}

void expectInvalid(pure_uav::Communicator& comm, const char* message) {
    float altitude_m = 123.0F;
    check(!comm.getAltitudeLocal(altitude_m, 200), message);
    check(altitude_m == 123.0F, "invalid altitude_local overwrote caller output");
}

void expectDistanceInvalid(pure_uav::Communicator& comm, const char* message) {
    pure_uav::DistanceDown distance;
    distance.range_m = 123.0F;
    check(!comm.getDistanceDown(distance, 200), message);
    check(distance.range_m == 123.0F, "invalid current_distance overwrote caller output");
}
}  // namespace

int main() {
    try {
        Pty pty;
        DevicePath device(pty.slave);
        const std::string config_file = device.directory + "/driver.yaml";
        {
            std::ofstream config(config_file);
            config << "communicate:\n  file: " << device.path << "\n  fcu_sysid: 9\n  fcu_compid: 42\n  heartbeat_timeout_ms: 250\n";
        }
        pure_uav::CommConfig cfg;
        check(pure_uav::loadCommConfig(config_file, cfg) && cfg.altitude_interval_us == 100000, "loadCommConfig altitude stream default");
        ::unlink(config_file.c_str());

        pure_uav::Communicator comm;
        check(comm.start(cfg), "start communicator");
        expectInvalid(comm, "altitude_local accepted before ALTITUDE arrived");
        check(comm.altitudeLocalAgeMs() == -1 && comm.getCountAltitude() == 0, "absent altitude_local has telemetry");
        heartbeat(pty.master, 9, 42, false, MAV_AUTOPILOT_PX4);
        check(waitFor([&] { return comm.isConnected(); }), "heartbeat missing");
        expectInvalid(comm, "altitude_local accepted without ALTITUDE message");

        sendAltitude(pty.master, 1000, 0.28F);
        float altitude_m = -1.0F;
        check(waitFor([&] { return comm.getAltitudeLocal(altitude_m, 200); }), "valid fused altitude_local missing");
        check(std::fabs(altitude_m - 0.28F) < 1e-5F, "wrong altitude_local value");
        check(comm.altitudeLocalAgeMs() >= 0 && comm.altitudeLocalAgeMs() < 200 && comm.getCountAltitude() == 1, "altitude_local metadata");

        auto altitude_count = comm.getCountAltitude();
        sendAltitude(pty.master, 2000, std::numeric_limits<float>::quiet_NaN());
        check(waitFor([&] { return comm.getCountAltitude() > altitude_count; }), "NaN ALTITUDE not received");
        expectInvalid(comm, "NaN altitude_local accepted or stale value retained");

        altitude_count = comm.getCountAltitude();
        sendAltitude(pty.master, 3000, -0.01F);
        check(waitFor([&] { return comm.getCountAltitude() > altitude_count; }), "negative ALTITUDE not received");
        check(waitFor([&] { return comm.getAltitudeLocal(altitude_m, 200); }), "negative altitude_local below local origin should be valid");
        check(std::fabs(altitude_m + 0.01F) < 1e-5F, "wrong negative altitude_local value");

        altitude_count = comm.getCountAltitude();
        sendAltitude(pty.master, 4000, 0.0F);
        check(waitFor([&] { return comm.getCountAltitude() > altitude_count && comm.getAltitudeLocal(altitude_m, 200); }), "zero altitude_local should be valid");
        check(altitude_m == 0.0F, "wrong zero altitude_local value");

        sendAltitude(pty.master, 5000, 0.42F);
        check(waitFor([&] { return comm.getAltitudeLocal(altitude_m, 200) && std::fabs(altitude_m - 0.42F) < 1e-5F; }), "updated altitude_local missing");
        std::this_thread::sleep_for(milliseconds(35));
        float stale_m = 123.0F;
        check(!comm.getAltitudeLocal(stale_m, 5) && stale_m == 123.0F, "expired altitude_local accepted");
        check(comm.getAltitudeLocal(altitude_m) && std::fabs(altitude_m - 0.42F) < 1e-5F, "default getter rejected current-session value");

        expectDistanceInvalid(comm, "current_distance accepted before DISTANCE_SENSOR arrived");
        check(comm.distanceDownAgeMs() == -1, "absent current_distance has telemetry age");
        sendDistance(pty.master, 1000, 25, 8);
        pure_uav::DistanceDown distance;
        check(waitFor([&] { return comm.getDistanceDown(distance, 200); }), "legacy downward current_distance missing");
        check(std::fabs(distance.range_m - 0.25F) < 1e-5F && distance.time_boot_ms == 1000, "25 cm was not converted to 0.25 m");
        check(comm.distanceDownAgeMs() >= 0 && comm.distanceDownAgeMs() < 200, "current_distance age invalid");

        sendDistance(pty.master, 2000, 37, 25);
        check(waitFor([&] { return comm.getDistanceDown(distance, 200) && distance.time_boot_ms == 2000; }), "PX4 v1.15 downward current_distance missing");
        check(std::fabs(distance.range_m - 0.37F) < 1e-5F, "37 cm was not converted to 0.37 m");

        sendDistance(pty.master, 3000, 42, 25);
        check(waitFor([&] { return comm.getDistanceDown(distance, 200) && distance.time_boot_ms == 3000; }), "updated current_distance missing");
        std::this_thread::sleep_for(milliseconds(35));
        pure_uav::DistanceDown stale_distance;
        stale_distance.range_m = 123.0F;
        check(!comm.getDistanceDown(stale_distance, 5) && stale_distance.range_m == 123.0F, "expired current_distance accepted");
        check(comm.getDistanceDown(distance) && std::fabs(distance.range_m - 0.42F) < 1e-5F, "default getter rejected current-session distance");

        sendDistance(pty.master, 4000, 0, 25);
        sendDistance(pty.master, 4100, 55, 0);
        std::this_thread::sleep_for(milliseconds(15));
        pure_uav::DistanceDown ignored;
        ignored.range_m = 123.0F;
        check(!comm.getDistanceDown(ignored, 5) && ignored.range_m == 123.0F, "invalid/other-orientation current_distance accepted");

        comm.stop();
        expectInvalid(comm, "stopped communicator returned cached altitude_local");
        expectDistanceInvalid(comm, "stopped communicator returned cached current_distance");
        check(comm.altitudeLocalAgeMs() == -1 && comm.getCountAltitude() == 0, "stopped communicator kept altitude_local metadata");
        check(comm.distanceDownAgeMs() == -1, "stopped communicator kept current_distance metadata");
        check(comm.start(cfg), "restart communicator");
        expectInvalid(comm, "new session returned old altitude_local");
        expectDistanceInvalid(comm, "new session returned old current_distance");
        heartbeat(pty.master, 9, 42, false, MAV_AUTOPILOT_PX4);
        check(waitFor([&] { return comm.isConnected(); }), "reconnected heartbeat missing");
        expectInvalid(comm, "new session returned old altitude_local after connect");
        expectDistanceInvalid(comm, "new session returned old current_distance after connect");
        sendAltitude(pty.master, 6000, 0.77F);
        sendDistance(pty.master, 6000, 77, 8);
        check(waitFor([&] { return comm.getAltitudeLocal(altitude_m, 200) && std::fabs(altitude_m - 0.77F) < 1e-5F; }), "new-session altitude_local missing");
        check(waitFor([&] { return comm.getDistanceDown(distance, 200) && std::fabs(distance.range_m - 0.77F) < 1e-5F; }), "new-session current_distance missing");
        comm.stop();
        expectDistanceInvalid(comm, "stopped restarted communicator returned current_distance");

        std::puts("PASS: ALTITUDE.altitude_local and DISTANCE_SENSOR.current_distance (cm→m, orientation 25/8), stale/invalid/session handling");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAIL: %s\n", error.what());
        return 1;
    }
}
