#include "OpenClKlt.h"
#include "OpenClKltKernel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ov_core {
namespace {
constexpr size_t lanes = 64;
bool sameImage(const cv::Mat &a, const cv::Mat &b) {
  return a.data == b.data && a.size() == b.size() && a.step == b.step;
}
}

OpenClKlt::OpenClKlt() {
  const char *value = std::getenv("PURE_VIO_OPENCL_KLT");
  requested_ = value != nullptr && std::strcmp(value, "1") == 0;
}

void OpenClKlt::disable(const std::string &reason) {
  if (requested_ && !disabled_) {
    std::fprintf(stderr, "[VIO] OpenCL KLT fallback to CPU: %s\n", reason.c_str());
  }
  disabled_ = true;
  frames_.clear();
}

bool OpenClKlt::initialize() {
  if (initialized_) return true;
  if (!cv::ocl::useOpenCL() || !(cv::ocl::Device::getDefault().type() & cv::ocl::Device::TYPE_GPU)) {
    disable("OpenCL GPU unavailable");
    return false;
  }
  const auto &device = cv::ocl::Device::getDefault();
  if (device.maxWorkGroupSize() < lanes || device.localMemSize() < 3 * lanes * sizeof(float)) {
    disable("device cannot support the 64-lane LK kernel");
    return false;
  }
  const cv::ocl::ProgramSource program("pure_vio", "sparse_klt", opencl_klt_source, "");
  cv::String build_log;
  auto create = [&](cv::ocl::Kernel &kernel, const char *name) {
    if (!kernel.create(name, program, "", &build_log)) {
      disable(std::string("kernel build failed: ") + name + " " + build_log);
      return false;
    }
    return true;
  };
  if (!create(down_, "pyramid_down") || !create(gradient_, "scharr") ||
      !create(lk_, "sparse_lk") || !create(reverse_seed_, "seed_reverse") ||
      !create(filter_, "check_reverse")) return false;
  if (lk_.workGroupSize() < lanes || lk_.localMemSize() > device.localMemSize()) {
    disable("compiled LK kernel exceeds device workgroup/local-memory limits");
    return false;
  }
  initialized_ = true;
  return true;
}

bool OpenClKlt::build(Frame &frame, const cv::Mat &image, int max_level, cv::Size window) {
  frame.host = image;
  // Stop at the same coarse-image size boundary as buildOpticalFlowPyramid.
  int levels = 1;
  cv::Size size = image.size();
  while (levels <= max_level) {
    size = cv::Size((size.width + 1) / 2, (size.height + 1) / 2);
    if (size.width <= window.width || size.height <= window.height) break;
    ++levels;
  }
  frame.image.resize(levels);
  frame.gradient.resize(levels);
  image.copyTo(frame.image[0]);
  using Arg = cv::ocl::KernelArg;
  for (int level = 0; level < levels; ++level) {
    if (level > 0) {
      const auto &previous = frame.image[level - 1];
      frame.image[level].create((previous.rows + 1) / 2, (previous.cols + 1) / 2, CV_8UC1);
      auto &current = frame.image[level];
      down_.args(Arg::ReadOnly(previous), Arg::WriteOnly(current));
      size_t global[] = {static_cast<size_t>(current.cols), static_cast<size_t>(current.rows)};
      if (!down_.run(2, global, nullptr, false)) return false;
    }
    const auto &current = frame.image[level];
    auto &gradient = frame.gradient[level];
    gradient.create(current.size(), CV_32FC2);
    gradient_.args(Arg::ReadOnly(current), Arg::WriteOnlyNoSize(gradient));
    size_t global[] = {static_cast<size_t>(current.cols), static_cast<size_t>(current.rows)};
    if (!gradient_.run(2, global, nullptr, false)) return false;
  }
  return true;
}

bool OpenClKlt::prepare(size_t camera, const cv::Mat &image, int max_level, cv::Size window) {
  if (!requested()) return false;
  try {
    if (image.type() != CV_8UC1 || image.empty() || max_level < 0 || max_level > 8 ||
        window.width <= 0 || window.height <= 0 || window.width > 15 || window.height > 15) {
      disable("unsupported image/pyramid/window parameters");
      return false;
    }
    if (!cv::ocl::useOpenCL()) {
      disable("OpenCL GPU unavailable or disabled on the camera thread");
      return false;
    }
    if (!initialize()) return false;
    auto &pair = frames_[camera];
    std::swap(pair.previous, pair.current);
    if (!build(pair.current, image, max_level, window)) {
      disable("GPU pyramid/gradient submission failed");
      return false;
    }
    return true;
  } catch (const cv::Exception &error) {
    disable(error.what());
    return false;
  }
}

bool OpenClKlt::flow(const Frame &from, const Frame &to, const cv::UMat &points,
                     cv::UMat &result, cv::UMat &status, cv::Size window, int iterations, float epsilon) {
  using Arg = cv::ocl::KernelArg;
  for (int level = static_cast<int>(from.image.size()) - 1; level >= 0; --level) {
    lk_.args(Arg::ReadOnly(from.image[level]), Arg::ReadOnlyNoSize(to.image[level]),
             Arg::ReadOnlyNoSize(from.gradient[level]), Arg::PtrReadOnly(points),
             Arg::PtrReadWrite(result), Arg::PtrReadWrite(status), window.width, window.height,
             level, iterations, epsilon);
    size_t global[] = {static_cast<size_t>(points.cols) * lanes};
    size_t local[] = {lanes};
    // OpenCV >= 4.5 只暴露公开接口 Kernel::run，旧版的 run_ 已不存在
    if (!lk_.run(1, global, local, false)) return false;
  }
  return true;
}

bool OpenClKlt::track(size_t camera, const cv::Mat &previous, const cv::Mat &current,
                      const std::vector<cv::Point2f> &points, std::vector<cv::Point2f> &predicted,
                      std::vector<uchar> &status, cv::Size window, double fb_threshold, double fb_motion_factor) {
  if (!requested() || points.empty() || points.size() != predicted.size()) return false;
  if (window.width <= 0 || window.height <= 0 || window.width > 15 || window.height > 15) {
    disable("unsupported LK window");
    return false;
  }
  const auto found = frames_.find(camera);
  if (found == frames_.end()) return false;
  const auto &from = found->second.previous;
  const auto &to = found->second.current;
  if (!sameImage(from.host, previous) || !sameImage(to.host, current)) return false;
  if (from.image.size() != to.image.size() || previous.size() != current.size()) return false;
  try {
    if (!cv::ocl::useOpenCL()) {
      disable("OpenCL was disabled on the tracking thread");
      return false;
    }
    const int count = static_cast<int>(points.size());
    cv::Mat(1, count, CV_32FC2, const_cast<cv::Point2f *>(points.data())).copyTo(points_);
    cv::Mat(1, count, CV_32FC2, predicted.data()).copyTo(forward_);
    forward_status_.create(1, count, CV_8UC1);
    forward_status_.setTo(cv::Scalar(1));
    if (!flow(from, to, points_, forward_, forward_status_, window, 15, 0.01f)) {
      disable("forward LK submission failed");
      return false;
    }
    if (fb_threshold > 0.0) {
      using Arg = cv::ocl::KernelArg;
      backward_.create(1, count, CV_32FC2);
      backward_status_.create(1, count, CV_8UC1);
      reverse_seed_.args(Arg::PtrReadOnly(forward_), Arg::PtrReadOnly(forward_status_),
                         Arg::PtrWriteOnly(backward_), Arg::PtrWriteOnly(backward_status_),
                         count, current.rows, current.cols);
      size_t global[] = {static_cast<size_t>(count)};
      if (!reverse_seed_.run(1, global, nullptr, false) ||
          !flow(to, from, forward_, backward_, backward_status_,
                cv::Size(std::min(11, window.width), std::min(11, window.height)), 10, 0.03f)) {
        disable("backward LK submission failed");
        return false;
      }
      filter_.args(Arg::PtrReadOnly(points_), Arg::PtrReadOnly(forward_), Arg::PtrReadOnly(backward_),
                   Arg::PtrReadWrite(forward_status_), Arg::PtrReadOnly(backward_status_),
                   count, static_cast<float>(fb_threshold), static_cast<float>(fb_motion_factor));
      global[0] = static_cast<size_t>(count);
      if (!filter_.run(1, global, nullptr, false)) {
        disable("forward/backward filter submission failed");
        return false;
      }
    }
    // Synchronize through readback before claiming execution or modifying the
    // caller's vectors. If any GPU step fails, CPU receives its original seeds.
    cv::Mat output, valid;
    forward_.copyTo(output);
    forward_status_.copyTo(valid);
    for (int i = 0; i < count; ++i) {
      if (!std::isfinite(output.at<cv::Point2f>(0, i).x) || !std::isfinite(output.at<cv::Point2f>(0, i).y)) {
        disable("non-finite LK output");
        return false;
      }
    }
    predicted.assign(output.ptr<cv::Point2f>(), output.ptr<cv::Point2f>() + count);
    status.assign(valid.ptr<uchar>(), valid.ptr<uchar>() + count);
    if (!announced_) {
      std::fprintf(stderr, "[VIO] OpenCL KLT executed on %s: cached GPU pyramids + forward LK%s\n",
                   cv::ocl::Device::getDefault().name().c_str(), fb_threshold > 0.0 ? " + backward LK/FB filter" : " (FB disabled)");
      announced_ = true;
    }
    return true;
  } catch (const cv::Exception &error) {
    disable(error.what());
    return false;
  }
}

} // namespace ov_core
