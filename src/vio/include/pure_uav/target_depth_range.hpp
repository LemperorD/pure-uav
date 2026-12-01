#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "pure_uav/depth_range.hpp"

namespace pure_uav {
// 目标像素与深度必须使用同一个时钟域。模板兼容检测结果及制导目标类型。
// 在视觉线程调用；每次先清除旧距离，不把测距计算放进制导 poll()。
template <class Target>
bool fillTargetDepthRange(Target& target, const DepthRangeProjector& depth, uint64_t color_timestamp_us) {
    target.has_range = false;
    target.range_m = 0.0;
    if (!target.present) return false;
    // 装甲板上有黑色/高光区域，单点中心采样容易落在深度空洞里；中心有效
    // 时优先用中心（距离最准），中心为空时再沿检测框水平方向找有效表面。
    const auto center = depth.sample(target.u_px, target.v_px, color_timestamp_us);
    if (center.has_range) {
        target.has_range = true;
        target.range_m = center.range_m;
        return true;
    }
    const double offsets[] = {-0.25, 0.25, -0.45, 0.45};
    double samples[4] = {};
    int count = 0;
    for (double fraction : offsets) {
        const double u = target.u_px + fraction * target.w_px;
        const auto sample = depth.sample(u, target.v_px, color_timestamp_us);
        if (sample.has_range) {
            samples[count++] = sample.range_m;
        }
    }
    if (count == 0) return false;
    std::sort(samples, samples + count);
    target.has_range = true;
    target.range_m = samples[count / 2];  // 中位数抗单个空洞/边缘深度
    return true;
}
}  // namespace pure_uav
