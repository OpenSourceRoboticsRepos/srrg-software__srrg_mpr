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
    sc::Float3Image total_pyramid_image;
    sc::FloatImage full_depth = pyr.getChannel(sci::PDPPyramidLevel::Depth,
                                               sci::PDPPyramidLevel::Plain);
    sc::FloatImage full_intensity = pyr.getChannel(
        sci::PDPPyramidLevel::Intensity, sci::PDPPyramidLevel::Plain);
    sc::Float3Image full_normals = pyr.getChannel(sci::PDPPyramidLevel::Normals,
                                                  sci::PDPPyramidLevel::Plain);
    sc::Float5Image full_folded;
    sci::foldFloat5Image(full_folded, full_intensity, full_depth, full_normals);
    sc::Float3Image full_assembled;
    sci::assembleFloat5Image(full_assembled, full_folded, 0.0, 1., 0.0, 0.3);

    sc::FloatImage full_drow_depth =
        pyr.getChannel(sci::PDPPyramidLevel::Depth,
                       sci::PDPPyramidLevel::RowDerivative) +
        0.5f;
    sc::FloatImage full_drow_intensity =
        pyr.getChannel(sci::PDPPyramidLevel::Intensity,
                       sci::PDPPyramidLevel::RowDerivative) +
        0.5f;
    sc::Float3Image full_drow_normals = pyr.getChannel(
        sci::PDPPyramidLevel::Normals, sci::PDPPyramidLevel::RowDerivative);
    sc::Float5Image full_drow_folded;
    sci::foldFloat5Image(full_drow_folded, full_drow_intensity, full_drow_depth,
                         full_drow_normals);
    sc::Float3Image full_drow_assembled;
    sci::assembleFloat5Image(full_drow_assembled, full_drow_folded, 0.0, 1.,
                             0.0, 0.3);

    sc::FloatImage full_dcol_depth =
        pyr.getChannel(sci::PDPPyramidLevel::Depth,
                       sci::PDPPyramidLevel::ColumnDerivative) +
        0.5f;
    sc::FloatImage full_dcol_intensity =
        pyr.getChannel(sci::PDPPyramidLevel::Intensity,
                       sci::PDPPyramidLevel::ColumnDerivative) +
        0.5f;
    sc::Float3Image full_dcol_normals = pyr.getChannel(
        sci::PDPPyramidLevel::Normals, sci::PDPPyramidLevel::ColumnDerivative);
    sc::Float5Image full_dcol_folded;
    sci::foldFloat5Image(full_dcol_folded, full_dcol_intensity, full_dcol_depth,
                         full_dcol_normals);
    sc::Float3Image full_dcol_assembled;
    sci::assembleFloat5Image(full_dcol_assembled, full_dcol_folded, 0.0, 1.,
                             0.0, 0.3);

    sci::stack3Images(total_pyramid_image, full_assembled, full_drow_assembled,
                      full_dcol_assembled);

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

  void VisualizeErrorImage(const sc::Float5Image& error_image,
                           int iteration,
                           const std::string& image_name = "ERROR Image") {
    cv::namedWindow(image_name, CV_WINDOW_NORMAL);
    cv::Mat image_dst;
    cv::Mat image3_dst;
    std::vector<cv::Mat> splitted_img;
    cv::split(error_image, splitted_img);
    std::vector<cv::Mat> normal_splitted;
    normal_splitted.resize(3);
    normal_splitted[0] = splitted_img[2] + 0.5f;
    normal_splitted[1] = splitted_img[3] + 0.5f;
    normal_splitted[2] = splitted_img[4] + 0.5f;
    cv::Mat normal_image;
    cv::merge(normal_splitted, normal_image);
    cv::hconcat(splitted_img[0] + 0.5f, splitted_img[1] + 0.5f,
                image_dst);  // horizontal

    sc::Float3Image image_dst_replicated_channels;
    std::vector<cv::Mat> image_dst_replicated(3);
    image_dst_replicated[0] = image_dst;
    image_dst_replicated[1] = image_dst;
    image_dst_replicated[2] = image_dst;
    cv::merge(image_dst_replicated, image_dst_replicated_channels);

    cv::hconcat(image_dst_replicated_channels, normal_image, image3_dst);
    std::string iter_str = "iteration: " + std::to_string(iteration);
    cv::putText(image3_dst, iter_str, cv::Point(0, 10), CV_FONT_HERSHEY_PLAIN,
                1.0f, cvScalar(255, 255, 255));
    cv::imshow(image_name, image3_dst);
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
