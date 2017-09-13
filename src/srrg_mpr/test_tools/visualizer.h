#pragma once

#include <opencv2/opencv.hpp>

#include <srrg_types/types.hpp>

#include <map>
#include <string>
#include <vector>

#include "srrg_projective_icp/pdp_pyramid.h"
#include "srrg_projective_icp/pdp_utils.h"

namespace sc = srrg_core;
namespace sci = srrg_projective_icp;

class Visualizer {
 public:
  enum class WindowStatus { UNINITIALIZED = 0, MOVED = 1 };
  void VisualizeImages(const sci::PDPPyramidLevel& pyr,
                       int scale,
                       int normal_window_size,
                       int normal_blur_size,
                       const std::string& image_name = "INPUT") {
    cv::namedWindow(image_name, CV_WINDOW_NORMAL);
    sc::Float3Image total_pyramid_image = pyr.getTiledChannels();

    std::string iter_str = "scale: 1/" + std::to_string(scale);
    cv::putText(total_pyramid_image, iter_str, cv::Point(0, 10),
                CV_FONT_HERSHEY_PLAIN, 1.0f, cvScalar(255, 255, 255));
    iter_str = "normal window: " + std::to_string(normal_window_size);
    cv::putText(total_pyramid_image, iter_str, cv::Point(0, 20),
                CV_FONT_HERSHEY_PLAIN, 1.0f, cvScalar(255, 255, 255));
    iter_str = "normal blur: " + std::to_string(normal_blur_size);
    cv::putText(total_pyramid_image, iter_str, cv::Point(0, 30),
                CV_FONT_HERSHEY_PLAIN, 1.0f, cvScalar(255, 255, 255));
    cv::imshow(image_name, total_pyramid_image);
  }

  void VisualizeErrorImage(const sc::Float3Image& error_image,
                           int iteration,
                           const std::string& image_name = "ERROR Image") {
    std::string iter_str = "iteration: " + std::to_string(iteration);
    cv::putText(error_image, iter_str, cv::Point(0, 10), CV_FONT_HERSHEY_PLAIN,
                1.0f, cvScalar(255, 255, 255));
    cv::imshow(image_name, error_image);
  }

  void MoveWindowIfNeeded(const std::string& image_name,
                          int xpos,
                          int ypos,
                          int resize_x = 400,
                          int resize_y = 100) {
    if (_window_status[image_name] == WindowStatus::MOVED) { return; }
    cv::resizeWindow(image_name, resize_x, resize_y);
    cv::moveWindow(image_name, xpos, ypos);
    _window_status[image_name] = WindowStatus::MOVED;
  }

 private:
  std::map<std::string, WindowStatus> _window_status;
};
