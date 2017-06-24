#pragma once

#include <opencv2/opencv.hpp>

#include <srrg_types/types.hpp>

#include <map>
#include <string>
#include <vector>

namespace sc = srrg_core;

class Visualizer {
 public:
  enum class WindowStatus { UNINITIALIZED = 0, MOVED = 1 };
  void VisualizeImages(const sc::Float5Image& image,
                       const sc::Float5Image& sobel_row_image,
                       const sc::Float5Image& sobel_col_image,
                       int scale,
                       int normal_window_size,
                       int normal_blur_size,
                       const std::string& image_name = "INPUT") {
    cv::namedWindow(image_name, CV_WINDOW_NORMAL);
    cv::Mat image_dst;
    cv::Mat image3_dst;
    std::vector<cv::Mat> splitted_img;
    cv::split(image, splitted_img);
    // cv::imshow("INPUT intensity", splitted_img[0]);
    // cv::imshow("INPUT depth", splitted_img[1]);
    std::vector<cv::Mat> normal_splitted;
    normal_splitted.resize(3);
    normal_splitted[0] = splitted_img[2] + 0.5f;
    normal_splitted[1] = splitted_img[3] + 0.5f;
    normal_splitted[2] = splitted_img[4] + 0.5f;
    cv::Mat normal_image;
    cv::merge(normal_splitted, normal_image);
    // cv::imshow("INPUT normals", normal_image);
    cv::hconcat(splitted_img[0], splitted_img[1] / 3.0f,
                image_dst);  // horizontal
    //  cv::imshow("composite", image_dst);

    cv::Mat sobel_row_dst;
    std::vector<cv::Mat> splitted_sobel_row_img;
    cv::split(sobel_row_image, splitted_sobel_row_img);
    //  cv::imshow("INPUT sobel row intensity", splitted_sobel_row_img[0]);
    // cv::imshow("INPUT sobel row depth", splitted_sobel_row_img[1]);
    std::vector<cv::Mat> normal_sobel_row_splitted;
    normal_sobel_row_splitted.resize(3);
    normal_sobel_row_splitted[0] = splitted_sobel_row_img[2] + 0.5f;
    normal_sobel_row_splitted[1] = splitted_sobel_row_img[3] + 0.5f;
    normal_sobel_row_splitted[2] = splitted_sobel_row_img[4] + 0.5f;
    cv::Mat normal_sobel_row_image;
    cv::merge(normal_sobel_row_splitted, normal_sobel_row_image);
    cv::hconcat(splitted_sobel_row_img[0] + 0.5f,
                splitted_sobel_row_img[1] + 0.5f, sobel_row_dst);
    // cv::imshow("INPUT sobel row normals", normal_sobel_row_image);

    cv::Mat sobel_col_dst;
    std::vector<cv::Mat> splitted_sobel_col_img;
    cv::split(sobel_col_image, splitted_sobel_col_img);
    // cv::imshow("INPUT sobel col intensity", splitted_sobel_col_img[0]);
    // cv::imshow("INPUT sobel col depth", splitted_sobel_col_img[1]);
    std::vector<cv::Mat> normal_sobel_col_splitted;
    normal_sobel_col_splitted.resize(3);
    normal_sobel_col_splitted[0] = splitted_sobel_col_img[2] + 0.5f;
    normal_sobel_col_splitted[1] = splitted_sobel_col_img[3] + 0.5f;
    normal_sobel_col_splitted[2] = splitted_sobel_col_img[4] + 0.5f;
    cv::Mat normal_sobel_col_image;
    cv::merge(normal_sobel_col_splitted, normal_sobel_col_image);
    cv::hconcat(splitted_sobel_col_img[0] + 0.5f,
                splitted_sobel_col_img[1] + 0.5f, sobel_col_dst);
    // cv::imshow("INPUT sobel col normals", normal_sobel_col_image);

    cv::vconcat(image_dst, sobel_row_dst, image_dst);
    cv::vconcat(image_dst, sobel_col_dst, image_dst);
    //  cv::imshow("INPUT",image_dst);

    sc::Float3Image image_dst_replicated_channels;
    std::vector<cv::Mat> image_dst_replicated(3);
    image_dst_replicated[0] = image_dst;
    image_dst_replicated[1] = image_dst;
    image_dst_replicated[2] = image_dst;
    cv::merge(image_dst_replicated, image_dst_replicated_channels);

    cv::vconcat(normal_image, normal_sobel_row_image, image3_dst);
    cv::vconcat(image3_dst, normal_sobel_col_image, image3_dst);

    cv::hconcat(image_dst_replicated_channels, image3_dst, image3_dst);
    std::string iter_str = "scale: 1/" + std::to_string(scale);
    cv::putText(image3_dst, iter_str, cv::Point(0, 10),
                CV_FONT_HERSHEY_PLAIN, 1.0f, cvScalar(255, 255, 255));
    iter_str = "normal window: " + std::to_string(normal_window_size);
    cv::putText(image3_dst, iter_str, cv::Point(0, 20),
                CV_FONT_HERSHEY_PLAIN, 1.0f, cvScalar(255, 255, 255));
    iter_str = "normal blur: " + std::to_string(normal_blur_size);
    cv::putText(image3_dst, iter_str, cv::Point(0, 30),
                CV_FONT_HERSHEY_PLAIN, 1.0f, cvScalar(255, 255, 255));
    cv::imshow(image_name, image3_dst);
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
    cv::putText(image3_dst, iter_str, cv::Point(0, 10),
                CV_FONT_HERSHEY_PLAIN, 1.0f, cvScalar(255, 255, 255));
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
