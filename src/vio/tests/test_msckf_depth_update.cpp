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
#include "update/UpdaterMSCKF.h"

namespace {

constexpr int kClones = 6;
constexpr double kTrueStep = 0.12;
constexpr double kEstimatedStep = 0.14;
constexpr float kDepthM = 5.5F;

struct Result {
    double end_position;
    long long updates;
};

Result estimate(double depth_sigma, double depth_max) {
    ov_msckf::StateOptions state_options;
    state_options.do_fej = true;
    auto state = std::make_shared<ov_msckf::State>(state_options);
    Eigen::Matrix<double, 8, 1> intrinsics;
    intrinsics << 455., 455., 320., 240., 0., 0., 0., 0.;
    auto camera = std::make_shared<ov_core::CamRadtan>(640, 480);
    camera->set_value(intrinsics);
    state->_cam_intrinsics_cameras[0] = camera;
    state->_cam_intrinsics.at(0)->set_value(intrinsics);
    state->_cam_intrinsics.at(0)->set_fej(intrinsics);

    std::vector<std::shared_ptr<ov_type::Type>> covariance_order{state->_imu};
    std::vector<double> times;
    for (int i = 0; i < kClones; ++i) {
        auto imu = state->_imu->value();
        imu(4) = i * kEstimatedStep;
        state->_imu->set_value(imu);
        state->_imu->set_fej(imu);
        state->_timestamp = 1.0 + .03 * i;
        times.push_back(state->_timestamp);
        ov_msckf::StateHelper::augment_clone(state, Eigen::Vector3d::Zero());
        covariance_order.push_back(state->_clones_IMU.at(times.back()));
    }
    Eigen::MatrixXd covariance = Eigen::MatrixXd::Identity(15 + 6 * kClones, 15 + 6 * kClones) * 1e-5;
    for (int i = 0; i < kClones; ++i) {
        covariance.diagonal().segment<3>(15 + 6 * i + 3).setConstant(.01);
    }
    ov_msckf::StateHelper::set_initial_covariance(state, covariance, covariance_order);

    std::vector<std::shared_ptr<ov_core::Feature>> features;
    for (int point = 0; point < 20; ++point) {
        auto feature = std::make_shared<ov_core::Feature>();
        feature->featid = point;
        for (int i = 0; i < kClones; ++i) {
            const Eigen::Vector2d normalized((-.9 + .45 * (point % 5) - i * kTrueStep) / kDepthM, (-.7 + .45 * (point / 5)) / kDepthM);
            feature->uvs[0].push_back(camera->distort_d(normalized).cast<float>());
            feature->uvs_norm[0].push_back(normalized.cast<float>());
            feature->timestamps[0].push_back(times[i]);
        }
        features.push_back(feature);
    }
    ov_msckf::UpdaterOptions options;
    options.depth_max_m = depth_max;
    options.depth_relative_sigma = depth_sigma;
    options.depth_reprojection_gate = 8.0;
    ov_core::FeatureInitializerOptions initializer;
    ov_msckf::UpdaterMSCKF updater(options, initializer);
    updater.set_depth_lookup([](double, float, float) { return kDepthM; });
    updater.update(state, features);
    const double end_position = state->_clones_IMU.at(times.back())->pos().x() - state->_clones_IMU.at(times.front())->pos().x();
    return {end_position, updater.diag_updates};
}

}  // namespace

int main() {
    try {
        const auto visual_only = estimate(0.0, 7.0);
        const auto depth_rejected = estimate(0.04, 4.5);
        const auto depth_fused = estimate(0.04, 7.0);
        if (visual_only.updates != 1 || depth_rejected.updates != 1 || depth_fused.updates != 1) {
            throw std::runtime_error("each valid track set should produce a visual update");
        }
        if (std::abs(visual_only.end_position - depth_rejected.end_position) > 1e-9) {
            throw std::runtime_error("out-of-range depth changed the visual update");
        }
        const double truth = kTrueStep * (kClones - 1);
        if (!(std::abs(depth_fused.end_position - truth) < 0.6 * std::abs(visual_only.end_position - truth))) {
            std::fprintf(stderr, "span: vision %.4f, depth %.4f, truth %.4f\n", visual_only.end_position, depth_fused.end_position, truth);
            throw std::runtime_error("inverse-depth observation did not correct the metric scale");
        }
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
