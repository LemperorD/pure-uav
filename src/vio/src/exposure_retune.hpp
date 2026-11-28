#pragma once

#include <algorithm>

namespace pure_uav {

struct ExposureRetuneLimits {
    int exp_min = 1;
    int exp_step = 1;
    int blur_cap = 104;
    int light_cap = 150;
    int gain_min = 0;
    int gain_cap = 40;
    bool strict_blur = false;
    double hi_thr = 170.0;
    double recover_blur_thr = 140.0;
    double lo_thr = 45.0;
    double severe_dark_thr = 25.0;
};

struct ExposureRetuneDecision {
    int exposure = 0;
    int gain = 0;
    bool changed = false;
    bool dark_capped = false;
};

// 运行中重测光决策：
// - 过暗时单调不减（先拉增益到上限，严暗时放宽曝光到 light_cap，绝不倒砍曝光）；
// - 有亮度余量时仅把长曝光平滑收回 blur_cap，不压过头；
// - 过曝时先降曝光再降增益。
inline ExposureRetuneDecision computeExposureRetune(int cur_exp, int cur_gain, double mean_now, const ExposureRetuneLimits& lim) noexcept {
    const int step = std::max(1, lim.exp_step);
    const int blur_floor = std::max(lim.exp_min, lim.blur_cap);
    const int dark_max = std::max(blur_floor, lim.light_cap);

    int new_exp = cur_exp;
    int new_gain = cur_gain;
    bool dark_capped = false;

    if (mean_now > lim.recover_blur_thr && cur_exp > blur_floor) {
        const int stepped = std::min(cur_exp - step, static_cast<int>(cur_exp * 2.0 / 3.0));
        new_exp = std::max(blur_floor, stepped);
    } else if (mean_now > lim.hi_thr) {
        const int stepped = std::min(cur_exp - step, static_cast<int>(cur_exp * 2.0 / 3.0));
        new_exp = std::max(lim.exp_min, stepped);
        if (new_exp == cur_exp) {
            new_gain = std::max(lim.gain_min, cur_gain - 8);
        }
    } else if (mean_now < lim.lo_thr) {
        if (cur_gain < lim.gain_cap) {
            new_gain = std::min(lim.gain_cap, cur_gain + 8);
        } else {
            const int target_cap = (!lim.strict_blur && mean_now < lim.severe_dark_thr) ? dark_max : blur_floor;
            if (cur_exp < target_cap) {
                const int stepped = std::max(cur_exp + step, static_cast<int>(cur_exp * 4.0 / 3.0));
                new_exp = std::min(target_cap, stepped);
            } else {
                dark_capped = true;
            }
            if (new_gain >= lim.gain_cap && new_exp >= target_cap) {
                dark_capped = true;
            }
        }
    }

    ExposureRetuneDecision decision;
    decision.exposure = new_exp;
    decision.gain = new_gain;
    decision.changed = (new_exp != cur_exp) || (new_gain != cur_gain);
    decision.dark_capped = dark_capped;
    return decision;
}

}  // namespace pure_uav
