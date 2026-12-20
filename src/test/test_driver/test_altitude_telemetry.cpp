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

void expectInvalid(pure_uav::Communicator& comm, const char* message) {
    float altitude_m = 123.0F;
    check(!comm.getAltitudeLocal(altitude_m, 200), message);
    check(altitude_m == 123.0F, "invalid altitude_local overwrote caller output");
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

        comm.stop();
        expectInvalid(comm, "stopped communicator returned cached altitude_local");
        check(comm.altitudeLocalAgeMs() == -1 && comm.getCountAltitude() == 0, "stopped communicator kept altitude_local metadata");
        check(comm.start(cfg), "restart communicator");
        expectInvalid(comm, "new session returned old altitude_local");
        heartbeat(pty.master, 9, 42, false, MAV_AUTOPILOT_PX4);
        check(waitFor([&] { return comm.isConnected(); }), "reconnected heartbeat missing");
        expectInvalid(comm, "new session returned old altitude_local after connect");
        sendAltitude(pty.master, 6000, 0.77F);
        check(waitFor([&] { return comm.getAltitudeLocal(altitude_m, 200) && std::fabs(altitude_m - 0.77F) < 1e-5F; }), "new-session altitude_local missing");
        comm.stop();

        std::puts("PASS: ALTITUDE.altitude_local parsing, negative/NaN/stale handling, and session reset");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAIL: %s\n", error.what());
        return 1;
    }
}
