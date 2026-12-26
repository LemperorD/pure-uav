#include "device_clock.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <vector>

namespace pure_uav {

namespace {
int64_t steadyNowNs() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}
int64_t systemNowUs() {
    using namespace std::chrono;
    return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
}
}  // namespace

void DeviceClock::clearLocked() {
    offsets_.clear();
    last_host_ns_ = 0;
    last_device_us_ = 0;
    estimate_ns_ = 0;
    has_estimate_ = false;
    since_recompute_ = 0;
    unix_offset_us_.reset();
}

void DeviceClock::reset() {
    std::scoped_lock lk(mtx_);
    clearLocked();
}

void DeviceClock::addSample(int64_t host_ns, uint64_t device_us) {
    std::scoped_lock lk(mtx_);
    if (host_ns <= 0 || device_us == 0 || device_us > static_cast<uint64_t>(std::numeric_limits<int64_t>::max() / 1000)) {
        return;
    }
    if (last_device_us_ != 0) {
        // 相机重启/回绕没被上层展开：清空重来，避免两段偏移混进同一个分位数。
        if (device_us < last_device_us_ && last_device_us_ - device_us > static_cast<uint64_t>(kRollbackUs)) {
            clearLocked();
            timebase_resets_.fetch_add(1);
            last_device_us_ = device_us;
            last_host_ns_ = host_ns;
            offsets_.push_back(host_ns - static_cast<int64_t>(device_us) * 1000);
            return;
        }
        if (device_us <= last_device_us_) {
            return;  // 重复/乱序
        }
    }
    offsets_.push_back(host_ns - static_cast<int64_t>(device_us) * 1000);
    if (offsets_.size() > kMaxSamples) {
        offsets_.pop_front();
    }
    last_device_us_ = device_us;
    last_host_ns_ = std::max(last_host_ns_, host_ns);
    if (!has_estimate_ || ++since_recompute_ >= 16) {
        recomputeLocked();
        since_recompute_ = 0;
    }
}

void DeviceClock::recomputeLocked() const {
    if (offsets_.size() < kMinSamples) {
        return;
    }
    std::vector<int64_t> values(offsets_.begin(), offsets_.end());
    const size_t k = values.size() / 20;  // 5% 分位：抗 USB/解码延迟毛刺
    std::nth_element(values.begin(), values.begin() + k, values.end());
    estimate_ns_ = values[k];
    has_estimate_ = true;
}

bool DeviceClock::valid() const {
    std::scoped_lock lk(mtx_);
    if (!has_estimate_ || offsets_.size() < kMinSamples) {
        return false;
    }
    return steadyNowNs() - last_host_ns_ < kMaxAgeNs;
}

int64_t DeviceClock::offsetNs() const {
    std::scoped_lock lk(mtx_);
    return estimate_ns_;
}

size_t DeviceClock::sampleCount() const {
    std::scoped_lock lk(mtx_);
    return offsets_.size();
}

uint64_t DeviceClock::lastDeviceUs() const {
    std::scoped_lock lk(mtx_);
    return last_device_us_;
}

bool DeviceClock::deviceToUnixUs(uint64_t device_us, uint64_t& unix_us) const {
    std::scoped_lock lk(mtx_);
    if (!has_estimate_ || device_us == 0) {
        return false;
    }
    const int64_t host_ns = static_cast<int64_t>(device_us) * 1000 + estimate_ns_;
    if (host_ns <= 0) {
        return false;
    }
    if (!unix_offset_us_) {
        unix_offset_us_ = systemNowUs() - host_ns / 1000;
    }
    const int64_t value = host_ns / 1000 + *unix_offset_us_;
    if (value <= 0) {
        return false;
    }
    unix_us = static_cast<uint64_t>(value);
    return true;
}

}  // namespace pure_uav
