#include "fcu_clock.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

namespace pure_uav {

namespace {
int64_t steadyNowNs() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}
bool subtractChecked(int64_t a, int64_t b, int64_t& result) {
    if ((b > 0 && a < std::numeric_limits<int64_t>::min() + b) || (b < 0 && a > std::numeric_limits<int64_t>::max() + b)) {
        return false;
    }
    result = a - b;
    return true;
}
}  // namespace

void FcuClock::clearLocked() {
    samples_.clear();
    last_host_ns_ = 0;
    estimate_ns_ = 0;
    slope_ = 1e-3;
    intercept_us_ = 0;
    has_slope_ = false;
    has_estimate_ = false;
    since_recompute_ = 0;
    last_imu_us_ = 0;
    unix_offset_us_.reset();
}

FcuClock::AddResult FcuClock::addSample(int64_t host_ns, uint64_t imu_timestamp_us) {
    std::scoped_lock lk(mtx_);

    if (host_ns < 0 || imu_timestamp_us == 0 || imu_timestamp_us > static_cast<uint64_t>(std::numeric_limits<int64_t>::max() / 1000)) {
        out_of_order_.fetch_add(1);
        return AddResult::kOutOfOrder;
    }
    if (last_imu_us_ != 0) {
        // 显著回退 = 飞控重启（boot 时间从 ~0 重来）。必须清空旧样本，
        // 否则新旧两个时间基的 offset 会混在同一个 5% 分位里，映射结果直接错几百秒。
        const bool rollback = imu_timestamp_us < last_imu_us_ && last_imu_us_ - imu_timestamp_us > static_cast<uint64_t>(kRollbackUs);
        const int64_t host_delta_us = std::max<int64_t>(0, (host_ns - last_host_ns_) / 1000);
        const bool forward_jump = imu_timestamp_us > last_imu_us_ && imu_timestamp_us - last_imu_us_ > static_cast<uint64_t>(host_delta_us + kRollbackUs);
        if (rollback || forward_jump) {
            clearLocked();
            timebase_resets_.fetch_add(1);
            last_imu_us_ = imu_timestamp_us;
            samples_.push_back(Sample{host_ns, imu_timestamp_us});
            last_host_ns_ = host_ns;
            return AddResult::kTimebaseReset;
        }
        // 重复帧 / 轻微乱序：丢弃，不污染偏移估计（主机时钟也不回退）
        if (imu_timestamp_us <= last_imu_us_) {
            out_of_order_.fetch_add(1);
            return AddResult::kOutOfOrder;
        }
    }

    samples_.push_back(Sample{host_ns, imu_timestamp_us});
    if (samples_.size() > kMaxSamples) {
        samples_.pop_front();
    }
    last_imu_us_ = imu_timestamp_us;
    last_host_ns_ = std::max(last_host_ns_, host_ns);
    if (!has_estimate_ || ++since_recompute_ >= 16) {
        recomputeLocked();
        since_recompute_ = 0;
    }
    return AddResult::kOk;
}

void FcuClock::recomputeLocked() const {
    if (samples_.size() < kMinSamples) {
        return;
    }
    // 退化偏移（5% 分位，抗串口延迟毛刺）：窗口太短或速率拟合失败时使用。
    std::vector<int64_t> offs;
    offs.reserve(samples_.size());
    for (const auto& s : samples_) {
        offs.push_back(s.host_ns - static_cast<int64_t>(s.imu_us) * 1000);
    }
    const size_t k = offs.size() / 20;
    std::nth_element(offs.begin(), offs.begin() + k, offs.end());
    estimate_ns_ = offs[k];
    has_estimate_ = true;

    // 速率拟合 fcu_us = slope * host_ns + intercept：
    // SITL 锁步下 RTF<1 时飞控时钟走得比主机慢，固定偏移会按 (1-RTF) 秒/秒 漂移，
    // 图像时刻被映射到 IMU 历史之外，imuCoversImage 永不成立，表现为几乎每帧都被丢弃。
    has_slope_ = false;
    const int64_t span_ns = samples_.back().host_ns - samples_.front().host_ns;
    if (span_ns < kMinSpanNs) {
        return;
    }
    const double n = static_cast<double>(samples_.size());
    const double x0 = static_cast<double>(samples_.front().host_ns);
    double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
    for (const auto& s : samples_) {
        const double x = static_cast<double>(s.host_ns) - x0;
        const double y = static_cast<double>(s.imu_us);
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }
    const double denom = n * sxx - sx * sx;
    if (!(denom > 0.0)) {
        return;
    }
    const double a = (n * sxy - sx * sy) / denom;
    // 合理范围 0.1x..10x 标称（标称 1e-3 µs/ns）；越界说明窗口混进了异常样本。
    if (!std::isfinite(a) || a < 1e-4 || a > 1e-2) {
        return;
    }
    const double c = (sy - a * sx) / n;  // 相对 x0 的截距
    const double b = c - a * x0;         // 还原到绝对 host_ns
    if (!std::isfinite(b)) {
        return;
    }
    slope_ = a;
    intercept_us_ = b;
    has_slope_ = true;
}

bool FcuClock::valid() const {
    std::scoped_lock lk(mtx_);
    if (!has_estimate_ || samples_.size() < kMinSamples) {
        return false;
    }
    return (steadyNowNs() - last_host_ns_) < kMaxAgeNs;
}

bool FcuClock::hostToFcuUs(int64_t host_ns, uint64_t& imu_us) const {
    std::scoped_lock lk(mtx_);
    return hostToFcuUsLocked(host_ns, imu_us);
}

bool FcuClock::hostToFcuUsLocked(int64_t host_ns, uint64_t& imu_us) const {
    if (!has_estimate_ || samples_.size() < kMinSamples) {
        return false;
    }
    if ((steadyNowNs() - last_host_ns_) >= kMaxAgeNs) {
        return false;
    }
    if (host_ns < 0) {
        return false;
    }
    double fcu_us_d = 0.0;
    if (has_slope_) {
        fcu_us_d = slope_ * static_cast<double>(host_ns) + intercept_us_;
    } else {
        int64_t ns = 0;
        if (!subtractChecked(host_ns, estimate_ns_, ns) || ns < 0) {
            return false;
        }
        fcu_us_d = static_cast<double>(ns) / 1000.0;
    }
    if (!std::isfinite(fcu_us_d) || fcu_us_d < 0.0) {
        return false;
    }
    imu_us = static_cast<uint64_t>(std::llround(fcu_us_d));
    return true;
}

bool FcuClock::fcuToUnixUs(uint64_t imu_us, uint64_t& unix_us) const {
    std::scoped_lock lk(mtx_);
    if (imu_us == 0 || imu_us > static_cast<uint64_t>(std::numeric_limits<int64_t>::max() / 1000) || !has_estimate_ || samples_.size() < kMinSamples || steadyNowNs() - last_host_ns_ >= kMaxAgeNs) {
        return false;
    }
    if (!unix_offset_us_.has_value()) {
        // 同时采样两种主机时钟，用单调时钟采样区间的中点减少读钟误差。
        // 只锁存一次：这里锁的是 steady→Unix 的固定差，速率由 (slope, intercept) 负责。
        const int64_t before_ns = steadyNowNs();
        const int64_t now_unix_us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
        const int64_t after_ns = steadyNowNs();
        if (now_unix_us <= 0) {
            return false;
        }
        const int64_t mid_ns = before_ns + (after_ns - before_ns) / 2;
        unix_offset_us_ = now_unix_us - mid_ns / 1000;
    }
    // 先用同一组 (slope, intercept) 还原 host 单调纳秒，再加锁存的 Unix 差。
    double host_ns_d = 0.0;
    if (has_slope_) {
        if (!(slope_ > 0.0)) {
            return false;
        }
        host_ns_d = (static_cast<double>(imu_us) - intercept_us_) / slope_;
    } else {
        host_ns_d = static_cast<double>(imu_us) * 1000.0 + static_cast<double>(estimate_ns_);
    }
    if (!std::isfinite(host_ns_d) || host_ns_d <= 0.0) {
        return false;
    }
    const double unix_d = host_ns_d / 1000.0 + static_cast<double>(*unix_offset_us_);
    if (!std::isfinite(unix_d) || unix_d <= 0.0) {
        return false;
    }
    unix_us = static_cast<uint64_t>(std::llround(unix_d));
    return true;
}

int64_t FcuClock::offsetNs() const {
    std::scoped_lock lk(mtx_);
    return estimate_ns_;
}

size_t FcuClock::sampleCount() const {
    std::scoped_lock lk(mtx_);
    return samples_.size();
}

uint64_t FcuClock::lastImuTimestampUs() const {
    std::scoped_lock lk(mtx_);
    return last_imu_us_;
}

void FcuClock::reset() {
    std::scoped_lock lk(mtx_);
    clearLocked();
}

}  // namespace pure_uav
