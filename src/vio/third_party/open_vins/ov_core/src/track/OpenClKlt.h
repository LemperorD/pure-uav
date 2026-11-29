// Optional buffer-based OpenCL sparse LK backend. GPL-3.0-or-later, like TrackKLT.
#pragma once

#include <map>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/ocl.hpp>

namespace ov_core {

// Owned by one TrackKLT and used on its camera processing thread. The mono path
// retains two GPU pyramids per camera. Stereo/multi-camera parallel tracking
// continues to use TrackKLT's CPU implementation.
class OpenClKlt {
public:
  OpenClKlt();
  bool requested() const { return requested_ && !disabled_; }
  bool prepare(size_t camera, const cv::Mat &image, int max_level, cv::Size window);
  bool track(size_t camera, const cv::Mat &previous, const cv::Mat &current,
             const std::vector<cv::Point2f> &points, std::vector<cv::Point2f> &predicted,
             std::vector<uchar> &status, cv::Size window, double fb_threshold, double fb_motion_factor);
  void disable(const std::string &reason);

private:
  struct Frame {
    cv::Mat host; // Retain the image allocation used to identify cached frames.
    std::vector<cv::UMat> image, gradient;
  };
  struct Frames { Frame previous, current; };
  bool initialize();
  bool build(Frame &frame, const cv::Mat &image, int max_level, cv::Size window);
  bool flow(const Frame &from, const Frame &to, const cv::UMat &points,
            cv::UMat &result, cv::UMat &status, cv::Size window, int iterations, float epsilon);

  bool requested_ = false, disabled_ = false, initialized_ = false, announced_ = false;
  std::map<size_t, Frames> frames_;
  cv::ocl::Kernel down_, gradient_, lk_, reverse_seed_, filter_;
  cv::UMat points_, forward_, backward_, forward_status_, backward_status_;
};

} // namespace ov_core
