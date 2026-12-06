#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <vector>

#include "cam/CamRadtan.h"
#include "feat/Feature.h"
#include "feat/FeatureInitializerOptions.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "state/StateOptions.h"
#include "types/Landmark.h"
#include "types/LandmarkRepresentation.h"
#include "update/UpdaterOptions.h"
#include "update/UpdaterSLAM.h"

namespace {

void check(bool condition, const char* why) {
    if (!condition) {
        throw std::runtime_error(why);
    }
}

struct TestRig {
    ov_msckf::StateOptions state_opt;
    ov_msckf::UpdaterOptions slam_opt;
    ov_msckf::UpdaterOptions aruco_opt;
    ov_core::FeatureInitializerOptions fi_opt;
    std::shared_ptr<ov_msckf::State> state;
    std::shared_ptr<ov_core::CamRadtan> cam;
    std::unique_ptr<ov_msckf::UpdaterSLAM> updater;
    std::vector<double> clone_times;

    TestRig() {
        state_opt.do_fej = true;
        state_opt.num_cameras = 1;
        state_opt.max_clone_size = 11;
        state_opt.max_slam_features = 50;
        state_opt.max_aruco_features = 1024;
        state_opt.do_calib_camera_pose = true;
        state_opt.feat_rep_slam = ov_type::LandmarkRepresentation::Representation::ANCHORED_MSCKF_INVERSE_DEPTH;
        state_opt.feat_rep_aruco = ov_type::LandmarkRepresentation::Representation::ANCHORED_MSCKF_INVERSE_DEPTH;

        slam_opt.chi2_multipler = 3.0;
        slam_opt.sigma_pix = 1.2;
        aruco_opt = slam_opt;

        state = std::make_shared<ov_msckf::State>(state_opt);

        Eigen::VectorXd cam_calib(8);
        cam_calib << 455.0, 455.0, 320.0, 240.0, 0.0, 0.0, 0.0, 0.0;
        cam = std::make_shared<ov_core::CamRadtan>(640, 480);
        cam->set_value(cam_calib);
        state->_cam_intrinsics_cameras[0] = cam;
        state->_cam_intrinsics.at(0)->set_value(cam_calib);
        state->_cam_intrinsics.at(0)->set_fej(cam_calib);

        Eigen::Matrix<double, 7, 1> extrin;
        extrin << 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0;
        state->_calib_IMUtoCAM.at(0)->set_value(extrin);
        state->_calib_IMUtoCAM.at(0)->set_fej(extrin);

        // Zero-parallax static clones at t = 1.00 .. 1.15 s.
        for (int i = 0; i < 6; ++i) {
            const double t = 1.00 + 0.03 * static_cast<double>(i);
            state->_timestamp = t;
            ov_msckf::StateHelper::augment_clone(state, Eigen::Vector3d::Zero());
            clone_times.push_back(t);
        }

        updater = std::make_unique<ov_msckf::UpdaterSLAM>(slam_opt, aruco_opt, fi_opt);
    }

    std::vector<std::shared_ptr<ov_core::Feature>> makeStaticFeatures(size_t count, double z_m, double outlier_last_px = 0.0) const {
        std::vector<std::shared_ptr<ov_core::Feature>> feats;
        for (size_t i = 0; i < count; ++i) {
            auto feat = std::make_shared<ov_core::Feature>();
            feat->featid = 2000 + i;  // >= max_aruco_features
            feat->to_delete = false;
            const double xn = -0.3 + 0.15 * static_cast<double>(i);
            const double yn = -0.2 + 0.10 * static_cast<double>(i);
            const Eigen::Vector2d uv_norm(xn, yn);
            const Eigen::Vector2d uv_dist = cam->distort_d(uv_norm);
            for (size_t k = 0; k < clone_times.size(); ++k) {
                Eigen::Vector2f uv = uv_dist.cast<float>();
                if (k + 1 == clone_times.size() && outlier_last_px > 0.0) {
                    uv(0) += static_cast<float>(outlier_last_px);
                }
                const Eigen::Vector2d uvn_obs = cam->undistort_d(uv.cast<double>());
                feat->uvs[0].push_back(uv);
                feat->uvs_norm[0].push_back(uvn_obs.cast<float>());
                feat->timestamps[0].push_back(clone_times[k]);
            }
            (void)z_m;
            feats.push_back(feat);
        }
        return feats;
    }
};

void checkNoDepthFailsAtZeroParallax() {
    TestRig rig;
    auto feats = rig.makeStaticFeatures(5, 2.5);
    rig.updater->delayed_init(rig.state, feats);
    check(rig.state->_features_SLAM.empty(), "zero parallax without depth should initialize 0 SLAM landmarks");
    check(rig.updater->diag_slam_depth_init == 0, "diag_slam_depth_init should remain 0");
}

void checkDepthInitAndSubsequentUpdate() {
    TestRig rig;
    rig.updater->set_depth_lookup([](double, float, float) { return 2.5F; });
    auto feats = rig.makeStaticFeatures(5, 2.5);
    rig.updater->delayed_init(rig.state, feats);

    check(rig.state->_features_SLAM.size() == 5, "all 5 static features should initialize via depth fallback");
    check(rig.updater->diag_slam_depth_init == 5, "diag_slam_depth_init should equal 5");

    for (const auto& kv : rig.state->_features_SLAM) {
        const Eigen::Vector3d xyz = kv.second->get_xyz(false);
        check(xyz.allFinite() && std::abs(xyz(2) - 2.5) < 0.05, "initialized landmark depth mismatches 2.5m");
        check(!kv.second->should_marg, "valid depth landmark unexpectedly marked should_marg");
    }

    const Eigen::MatrixXd cov = ov_msckf::StateHelper::get_full_covariance(rig.state);
    check(cov.allFinite(), "state covariance contains non-finite entries after depth init");
    check((cov - cov.transpose()).cwiseAbs().maxCoeff() < 1e-9, "state covariance lost symmetry after depth init");
    for (Eigen::Index i = 0; i < cov.rows(); ++i) {
        check(cov(i, i) > 0.0, "state covariance diagonal is non-positive after depth init");
    }

    // Add one more static clone and verify UpdaterSLAM::update succeeds at zero parallax.
    const double t_next = rig.clone_times.back() + 0.03;
    rig.state->_timestamp = t_next;
    ov_msckf::StateHelper::augment_clone(rig.state, Eigen::Vector3d::Zero());
    rig.clone_times.push_back(t_next);

    auto upd_feats = rig.makeStaticFeatures(5, 2.5);
    const long long calls_before = ov_msckf::StateHelper::total_ekf_update_calls;
    rig.updater->update(rig.state, upd_feats);
    check(ov_msckf::StateHelper::total_ekf_update_calls > calls_before, "subsequent SLAM update did not execute EKFUpdate");
    for (const auto& kv : rig.state->_features_SLAM) {
        check(kv.second->update_fail_count == 0, "depth-initialized SLAM landmark failed subsequent update");
    }
}

void checkBadDepthsAndOutliersRejected() {
    for (const float bad_z : {0.1F, 10.0F, -1.0F}) {
        TestRig rig;
        rig.updater->set_depth_lookup([bad_z](double, float, float) { return bad_z; });
        auto feats = rig.makeStaticFeatures(5, 2.5);
        rig.updater->delayed_init(rig.state, feats);
        check(rig.state->_features_SLAM.empty(), "out-of-range depth should be rejected");
    }

    TestRig rig_outlier;
    rig_outlier.updater->set_depth_lookup([](double, float, float) { return 2.5F; });
    auto bad_feats = rig_outlier.makeStaticFeatures(5, 2.5, 15.0);
    rig_outlier.updater->delayed_init(rig_outlier.state, bad_feats);
    check(rig_outlier.state->_features_SLAM.empty(), "inconsistent pixel track should fail reprojection check");
}

}  // namespace

int main() {
    try {
        checkNoDepthFailsAtZeroParallax();
        checkDepthInitAndSubsequentUpdate();
        checkBadDepthsAndOutliersRejected();
        std::puts("PASS: SLAM depth fallback initialization and subsequent EKF update at zero parallax");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
