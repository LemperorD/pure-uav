#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>

#include "communicator.hpp"
#include "pty_test_helpers.hpp"

using namespace wire_test;

namespace {
void sendAltitude(int fd, uint64_t time_usec, float bottom_clearance) {
    mavlink_message_t message{};
    mavlink_msg_altitude_pack(9, 42, &message, time_usec, 1.0F, 2.0F, 3.0F, 4.0F, 5.0F, bottom_clearance);
    send(fd, message);
}

void expectInvalid(pure_uav::Communicator& comm, const char* message) {
    float clearance_m = 123.0F;
    check(!comm.getBottomClearance(clearance_m, 200), message);
    check(clearance_m == 123.0F, "invalid bottom_clearance overwrote caller output");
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
        expectInvalid(comm, "bottom_clearance accepted before ALTITUDE arrived");
        check(comm.bottomClearanceAgeMs() == -1 && comm.getCountAltitude() == 0, "absent bottom_clearance has telemetry");
        heartbeat(pty.master, 9, 42, false, MAV_AUTOPILOT_PX4);
        check(waitFor([&] { return comm.isConnected(); }), "heartbeat missing");
        expectInvalid(comm, "bottom_clearance accepted without ALTITUDE message");

        sendAltitude(pty.master, 1000, 0.28F);
        float clearance_m = -1.0F;
        check(waitFor([&] { return comm.getBottomClearance(clearance_m, 200); }), "valid fused bottom_clearance missing");
        check(std::fabs(clearance_m - 0.28F) < 1e-5F, "wrong bottom_clearance value");
        check(comm.bottomClearanceAgeMs() >= 0 && comm.bottomClearanceAgeMs() < 200 && comm.getCountAltitude() == 1, "bottom_clearance metadata");

        auto altitude_count = comm.getCountAltitude();
        sendAltitude(pty.master, 2000, std::numeric_limits<float>::quiet_NaN());
        check(waitFor([&] { return comm.getCountAltitude() > altitude_count; }), "NaN ALTITUDE not received");
        expectInvalid(comm, "NaN bottom_clearance accepted or stale value retained");

        altitude_count = comm.getCountAltitude();
        sendAltitude(pty.master, 3000, -0.01F);
        check(waitFor([&] { return comm.getCountAltitude() > altitude_count; }), "negative ALTITUDE not received");
        expectInvalid(comm, "negative bottom_clearance accepted");

        altitude_count = comm.getCountAltitude();
        sendAltitude(pty.master, 4000, 0.0F);
        check(waitFor([&] { return comm.getCountAltitude() > altitude_count && comm.getBottomClearance(clearance_m, 200); }), "zero bottom_clearance should be valid");
        check(clearance_m == 0.0F, "wrong zero bottom_clearance value");

        sendAltitude(pty.master, 5000, 0.42F);
        check(waitFor([&] { return comm.getBottomClearance(clearance_m, 200) && std::fabs(clearance_m - 0.42F) < 1e-5F; }), "updated bottom_clearance missing");
        std::this_thread::sleep_for(milliseconds(35));
        float stale_m = 123.0F;
        check(!comm.getBottomClearance(stale_m, 5) && stale_m == 123.0F, "expired bottom_clearance accepted");
        check(comm.getBottomClearance(clearance_m) && std::fabs(clearance_m - 0.42F) < 1e-5F, "default getter rejected current-session value");

        comm.stop();
        expectInvalid(comm, "stopped communicator returned cached bottom_clearance");
        check(comm.bottomClearanceAgeMs() == -1 && comm.getCountAltitude() == 0, "stopped communicator kept bottom_clearance metadata");
        check(comm.start(cfg), "restart communicator");
        expectInvalid(comm, "new session returned old bottom_clearance");
        heartbeat(pty.master, 9, 42, false, MAV_AUTOPILOT_PX4);
        check(waitFor([&] { return comm.isConnected(); }), "reconnected heartbeat missing");
        expectInvalid(comm, "new session returned old bottom_clearance after connect");
        sendAltitude(pty.master, 6000, 0.77F);
        check(waitFor([&] { return comm.getBottomClearance(clearance_m, 200) && std::fabs(clearance_m - 0.77F) < 1e-5F; }), "new-session bottom_clearance missing");
        comm.stop();

        std::puts("PASS: ALTITUDE.bottom_clearance parsing, invalid/stale rejection, and session reset");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "FAIL: %s\n", error.what());
        return 1;
    }
}
