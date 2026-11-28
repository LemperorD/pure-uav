#include <cstdio>
#include <stdexcept>

#include "exposure_retune.hpp"

namespace {

void check(bool condition, const char* why) {
    if (!condition) {
        throw std::runtime_error(why);
    }
}

void checkRecordedDarkDropRegression() {
    // Exact scenario from rec_20261128_134209 at t=23.07s:
    // startup locked 15.0 ms (150) & gain 40, while blur_cap=37 (3.7 ms).
    // Moving into a dim area (mean=32.3 < 45) must NEVER slash exposure down to blur_cap.
    pure_uav::ExposureRetuneLimits lim;
    lim.exp_min = 1;
    lim.exp_step = 1;
    lim.blur_cap = 37;
    lim.light_cap = 150;
    lim.gain_min = 0;
    lim.gain_cap = 40;
    lim.strict_blur = false;

    const auto d = pure_uav::computeExposureRetune(150, 40, 32.3, lim);
    check(d.exposure == 150, "dark scene slashed exposure below current 15ms");
    check(d.gain == 40, "dark scene modified saturated gain");
    check(!d.changed, "already at cap for moderate dark should report unchanged");
    check(d.dark_capped, "saturated gain & >= target_cap should signal dark_capped");
}

void checkDarkRampMonotonic() {
    pure_uav::ExposureRetuneLimits lim;
    lim.blur_cap = 37;
    lim.light_cap = 150;
    lim.gain_cap = 64;
    lim.strict_blur = false;

    // Start bright (exp=37, gain=12) then enter severe dark (mean=12.0):
    // gain must climb first up to 64, then exposure climbs monotonically up to light_cap=150.
    int exp = 37;
    int gain = 12;
    for (int step = 0; step < 20; ++step) {
        const auto d = pure_uav::computeExposureRetune(exp, gain, 12.0, lim);
        check(d.exposure >= exp, "exposure decreased while dark");
        check(d.gain >= gain, "gain decreased while dark");
        if (gain < lim.gain_cap) {
            check(d.exposure == exp, "exposure jumped before gain reached cap");
        }
        exp = d.exposure;
        gain = d.gain;
    }
    check(gain == 64, "gain did not reach gain_cap");
    check(exp == 150, "severe dark did not relax exposure to light_cap");

    // Strict blur mode keeps exposure at blur_cap=37 even in severe dark.
    lim.strict_blur = true;
    const auto d_strict = pure_uav::computeExposureRetune(37, 12, 12.0, lim);
    check(d_strict.gain == 20 && d_strict.exposure == 37, "strict_blur should raise gain without raising exposure");
    const auto d_strict_cap = pure_uav::computeExposureRetune(37, 64, 12.0, lim);
    check(d_strict_cap.exposure == 37 && !d_strict_cap.changed && d_strict_cap.dark_capped, "strict_blur cap violated");
}

void checkModerateDarkCapsAtBlurCap() {
    pure_uav::ExposureRetuneLimits lim;
    lim.blur_cap = 37;
    lim.light_cap = 150;
    lim.gain_cap = 40;

    // Below blur_cap with moderate dark (25 <= mean < 45): raises up to blur_cap, never past it.
    int exp = 20;
    int gain = 40;
    for (int step = 0; step < 10; ++step) {
        const auto d = pure_uav::computeExposureRetune(exp, gain, 35.0, lim);
        check(d.exposure >= exp && d.exposure <= lim.blur_cap, "moderate dark exceeded blur_cap");
        exp = d.exposure;
    }
    check(exp == 37, "moderate dark did not reach blur_cap");

    // Above blur_cap with moderate dark: stays put, never drops.
    const auto hold = pure_uav::computeExposureRetune(100, 40, 35.0, lim);
    check(hold.exposure == 100 && !hold.changed, "moderate dark reduced exposure above blur_cap");
}

void checkBrightPullbackAndOverexposure() {
    pure_uav::ExposureRetuneLimits lim;
    lim.exp_min = 1;
    lim.exp_step = 1;
    lim.blur_cap = 37;
    lim.light_cap = 150;
    lim.gain_min = 0;
    lim.gain_cap = 40;

    // Bright headroom (>140) pulls long exposure down toward blur_cap without crossing below it.
    int exp = 150;
    int gain = 40;
    for (int step = 0; step < 10; ++step) {
        const auto d = pure_uav::computeExposureRetune(exp, gain, 150.0, lim);
        check(d.exposure <= exp && d.exposure >= lim.blur_cap, "bright pullback crossed blur_cap");
        exp = d.exposure;
    }
    check(exp == 37, "bright pullback did not settle at blur_cap");

    // Overexposure (>170) drops exposure to exp_min first, then drops gain to gain_min.
    exp = 37;
    gain = 40;
    for (int step = 0; step < 30; ++step) {
        const auto d = pure_uav::computeExposureRetune(exp, gain, 200.0, lim);
        check(d.exposure <= exp && d.gain <= gain, "overexposure increased exposure or gain");
        exp = d.exposure;
        gain = d.gain;
    }
    check(exp == lim.exp_min && gain == lim.gain_min, "overexposure did not converge to min exposure and gain");
}

void checkSmallExposureStepProgress() {
    pure_uav::ExposureRetuneLimits lim;
    lim.exp_min = 1;
    lim.exp_step = 1;
    lim.blur_cap = 37;
    lim.light_cap = 150;
    lim.gain_cap = 40;

    // int(1 * 4.0 / 3.0) == 1 would stall without step progress guard.
    const auto d = pure_uav::computeExposureRetune(1, 40, 20.0, lim);
    check(d.changed && d.exposure >= 2, "tiny exposure stalled under 4/3 scaling");
}

}  // namespace

int main() {
    try {
        checkRecordedDarkDropRegression();
        checkDarkRampMonotonic();
        checkModerateDarkCapsAtBlurCap();
        checkBrightPullbackAndOverexposure();
        checkSmallExposureStepProgress();
        std::puts("PASS: exposure retune monotonic dark guard, blur pullback, and overexposure reduction");
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
