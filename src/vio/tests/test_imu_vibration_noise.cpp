#include <cmath>
#include <cstdio>
#include <random>
#include <stdexcept>
#include <vector>

#include "state/Propagator.h"
#include "utils/NoiseManager.h"
#include "utils/sensor_data.h"

namespace {

void check(bool condition, const char* why) {
    if (!condition) {
        throw std::runtime_error(why);
    }
}

ov_msckf::NoiseManager makeBaseNoises() {
    ov_msckf::NoiseManager noises;
    noises.sigma_w = 9.7223e-05;
    noises.sigma_w_2 = noises.sigma_w * noises.sigma_w;
    noises.sigma_wb = 5.0e-05;
    noises.sigma_wb_2 = noises.sigma_wb * noises.sigma_wb;
    noises.sigma_a = 1.0694e-03;
    noises.sigma_a_2 = noises.sigma_a * noises.sigma_a;
    noises.sigma_ab = 1.5e-04;
    noises.sigma_ab_2 = noises.sigma_ab * noises.sigma_ab;
    return noises;
}

std::vector<ov_core::ImuData> makeImuStream(double duration_s, double fs_hz, double std_w_sample, double std_a_sample, bool with_body_motion, uint32_t seed) {
    std::vector<ov_core::ImuData> out;
    std::mt19937 rng(seed);
    std::normal_distribution<double> nw(0.0, std_w_sample);
    std::normal_distribution<double> na(0.0, std_a_sample);

    const double dt = 1.0 / fs_hz;
    const int n = static_cast<int>(duration_s * fs_hz);
    constexpr double kPi = 3.14159265358979323846;
    for (int i = 0; i < n; ++i) {
        const double t = 10.0 + static_cast<double>(i) * dt;
        ov_core::ImuData d;
        d.timestamp = t;
        d.wm = Eigen::Vector3d(nw(rng), nw(rng), nw(rng));
        d.am = Eigen::Vector3d(na(rng), na(rng), 9.81 + na(rng));
        if (with_body_motion) {
            d.wm += Eigen::Vector3d(1.75 * std::sin(2.0 * kPi * 2.0 * t), 1.05 * std::cos(2.0 * kPi * 1.5 * t), 1.40 * std::sin(2.0 * kPi * 1.0 * t));
            d.am += Eigen::Vector3d(5.0 * std::sin(2.0 * kPi * 2.0 * t), 3.0 * std::cos(2.0 * kPi * 1.5 * t), 2.0 * std::sin(2.0 * kPi * 2.5 * t));
        }
        out.push_back(d);
    }
    return out;
}

void checkStaticAndHandheldStayAtBase() {
    const auto base = makeBaseNoises();
    const double fs = 142.0;

    // 静态桌面噪声略高于实验室 Allan 值（实测 ~2.7x），应落在 4x 死区内，保持基础噪声不变
    const auto static_imu = makeImuStream(0.5, fs, 2.6e-4 * std::sqrt(fs), 1.4e-3 * std::sqrt(fs), false, 101);
    double sw = 0.0;
    double sa = 0.0;
    ov_msckf::Propagator::estimate_vibration_noise(static_imu, static_imu.back().timestamp, base, sw, sa);
    check(sw == base.sigma_w, "static IMU crossed gyro vibration deadband");
    check(sa == base.sigma_a, "static IMU crossed accel vibration deadband");

    // 剧烈低频手持运动（2 Hz / 5 m/s² / 100°/s），二阶差分应滤除机动信号并保持在死区内
    const auto handheld_imu = makeImuStream(0.5, fs, base.sigma_w * std::sqrt(fs), base.sigma_a * std::sqrt(fs), true, 202);
    ov_msckf::Propagator::estimate_vibration_noise(handheld_imu, handheld_imu.back().timestamp, base, sw, sa);
    check(sw == base.sigma_w, "smooth handheld 2Hz motion falsely inflated gyro noise");
    check(sa == base.sigma_a, "smooth handheld 2Hz motion falsely inflated accel noise");
}

void checkRotorVibrationInflatesNoiseAccurately() {
    const auto base = makeBaseNoises();
    const double fs = 142.0;
    const double target_sw = 0.005;
    const double target_sa = 0.12;
    const auto flight_imu = makeImuStream(0.5, fs, target_sw * std::sqrt(fs), target_sa * std::sqrt(fs), true, 303);

    double sw = 0.0;
    double sa = 0.0;
    ov_msckf::Propagator::estimate_vibration_noise(flight_imu, flight_imu.back().timestamp, base, sw, sa);
    check(std::isfinite(sw) && sw >= 0.002 && sw <= 0.015, "flight vibration gyro noise out of expected physical range");
    check(std::isfinite(sa) && sa >= 0.05 && sa <= 0.25, "flight vibration accel noise out of expected physical range");
}

void checkExtremeSpikeClampedAndSparseFallback() {
    const auto base = makeBaseNoises();
    const double fs = 142.0;

    // 极端冲击应被安全夹紧在 0.05 / 0.50 上限
    const auto spike_imu = makeImuStream(0.5, fs, 0.5 * std::sqrt(fs), 5.0 * std::sqrt(fs), false, 404);
    double sw = 0.0;
    double sa = 0.0;
    ov_msckf::Propagator::estimate_vibration_noise(spike_imu, spike_imu.back().timestamp, base, sw, sa);
    check(std::isfinite(sw) && std::abs(sw - 0.05) < 1e-12, "gyro vibration noise did not clamp to 0.05");
    check(std::isfinite(sa) && std::abs(sa - 0.50) < 1e-12, "accel vibration noise did not clamp to 0.50");

    // 稀疏样本（<6 个三元组）必须安全回退到基础噪声
    const auto sparse = makeImuStream(0.035, fs, 0.2 * std::sqrt(fs), 1.0 * std::sqrt(fs), false, 505);
    ov_msckf::Propagator::estimate_vibration_noise(sparse, sparse.back().timestamp, base, sw, sa);
    check(sw == base.sigma_w && sa == base.sigma_a, "sparse IMU window did not fall back to base noise");
}

void checkEnvelopeFastAttackSlowDecay() {
    const auto base = makeBaseNoises();
    double env_w = 0.0;
    double env_a = 0.0;
    double env_t = -1.0;
    double eff_w = 0.0;
    double eff_a = 0.0;

    // 静态/平稳工况：包络维持 0，输出严格等于基础噪声
    ov_msckf::Propagator::update_vibration_envelope(base.sigma_w, base.sigma_a, 10.0, base, env_w, env_a, env_t, eff_w, eff_a);
    ov_msckf::Propagator::update_vibration_envelope(base.sigma_w, base.sigma_a, 12.0, base, env_w, env_a, env_t, eff_w, eff_a);
    check(env_w == 0.0 && env_a == 0.0, "static calls polluted vibration envelope");
    check(eff_w == base.sigma_w && eff_a == base.sigma_a, "static effective noise altered");

    // 落地冲击 / 起飞振动：立即上升到瞬时峰
    ov_msckf::Propagator::update_vibration_envelope(0.05, 0.50, 60.0, base, env_w, env_a, env_t, eff_w, eff_a);
    check(std::abs(eff_w - 0.05) < 1e-12 && std::abs(eff_a - 0.50) < 1e-12, "envelope did not attack immediately");

    // 停桨后 +4s（恰好 1 个 tau=4s）：按 exp(-1) 平滑衰减，避免过快收紧导致余振期发散
    ov_msckf::Propagator::update_vibration_envelope(base.sigma_w, base.sigma_a, 64.0, base, env_w, env_a, env_t, eff_w, eff_a);
    check(std::abs(eff_w - 0.05 * std::exp(-1.0)) < 1e-6, "gyro envelope decay mismatch at +4s");
    check(std::abs(eff_a - 0.50 * std::exp(-1.0)) < 1e-6, "accel envelope decay mismatch at +4s");

    // 停桨 +30s 后：彻底衰减回基础 Allan 噪声
    ov_msckf::Propagator::update_vibration_envelope(base.sigma_w, base.sigma_a, 94.0, base, env_w, env_a, env_t, eff_w, eff_a);
    check(eff_w == base.sigma_w && eff_a == base.sigma_a, "envelope did not decay back to base noise after 30s");
    check(env_w == 0.0 && env_a == 0.0, "decayed envelope did not reset to 0");
}

}  // namespace

int main() {
    try {
        checkStaticAndHandheldStayAtBase();
        checkRotorVibrationInflatesNoiseAccurately();
        checkExtremeSpikeClampedAndSparseFallback();
        checkEnvelopeFastAttackSlowDecay();
        std::puts("PASS: IMU vibration noise estimator distinguishes static/handheld vs rotor vibration, clamps extremes, and decays smoothly");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
