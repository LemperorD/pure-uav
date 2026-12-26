#pragma once

#include <string>

#include "abstract_factory.hpp"
#include "glue/guidance_session.hpp"
#include "glue/mission_ports.hpp"
#include "glue/target_adapter.hpp"
#include "mission_roi_channel.hpp"
#include "mission_target_channel.hpp"
#include "startup/preflight_config.hpp"

namespace pure_uav::app {

// main 的任务门面：封装 VIO 发布锁、目标 IPC、时间映射与 Runtime 的组合。
// 生命周期由 main 管理；必须先停止检测监督，再析构本对象的目标通道。
class MissionService {
  public:
    MissionService(IVIO& vio, Communicator& comm, mission::RuntimeConfig config, GuidanceAppParams guidance, CameraCalibration camera, PreflightConfig preflight, int heartbeat_max_age_ms, int navigation_max_age_ms, bool detection_enabled, std::string strike_contact_file = {}, MissionPortOptions port_options = {});
    ~MissionService();
    int targetPublisherFd() const;
    int roiReceiverFd() const;
    const mission::RuntimeStatus& tick(bool return_requested, bool manual_takeover = false, bool strike_confirmed = false);
    void stop();
    bool guidanceReady() const;

  private:
    void publishRoi(std::int64_t now_ns);

    IVIO& vio_;
    Communicator& comm_;
    mission::RuntimeConfig config_;
    int navigation_max_age_ms_;
    std::string contact_state_path_;
    MissionTargetChannel channel_;
    MissionRoiChannel roi_channel_;
    MissionTargetPacket target_;
    guidance::flight::GuidanceCameraModel camera_model_;
    TargetAdapter target_adapter_;
    MavlinkMissionPort flight_;
    MissionGuidanceRunner guidance_;
    mission::MissionRuntime runtime_;
    // ROI 失效诊断：记录最近一次反投影的 u/v/range，输出到 [ROI] invalid 行。
    double roi_dbg_u_ = 0.0;
    double roi_dbg_v_ = 0.0;
    double roi_dbg_range_ = 0.0;
    double roi_dbg_z_cam_ = 0.0;
};

}  // namespace pure_uav::app
