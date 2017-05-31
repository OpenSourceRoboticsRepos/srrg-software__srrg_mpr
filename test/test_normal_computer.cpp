#include <gtest/gtest.h>

#include "srrg_projective_icp/normal_computer.h"

using namespace srrg_core;
using namespace srrg_projective_icp;

class TestNormalcomputer : public NormalComputer {
 public:
  TestNormalcomputer(const Float3Image& points_image,
                     int col_gap,
                     int row_gap,
                     int blur_window,
                     float max_distance)
      : NormalComputer{points_image, col_gap, row_gap, blur_window,
                       max_distance} {}
  inline const Float3Image points_image_border() const {
    return _points_image_border;
  }
  inline const Float3Image normal_image_border() const {
    return _normal_image_border;
  }
  inline const Float3Image normal_image_smooth() const {
    return _normal_image_smooth;
  }
};

TEST(NormalComputerTest, InitUniform) {
  Float3Image image = Float3Image::zeros(10, 10);
  image.setTo(cv::Vec3f(1, 1, 1));
  TestNormalcomputer normal_computer(image, 2, 2, 2, 0.1);
  Float3Image image_border = normal_computer.points_image_border();
  EXPECT_EQ(14, image_border.rows);
  EXPECT_EQ(14, image_border.cols);
  for (int r = 0; r < image_border.rows; ++r) {
    for (int c = 0; c < image_border.cols; ++c) {
      EXPECT_EQ(cv::Vec3f(1, 1, 1), image_border.at<cv::Vec3f>(r, c))
          << r << " " << c;
    }
  }
}

TEST(NormalComputerTest, InitHarder) {
  Float3Image image = Float3Image::zeros(10, 10);
  for (int r = 0; r < image.rows; ++r) {
    for (int c = 0; c < image.cols; ++c) {
      image.at<cv::Vec3f>(r, c) = cv::Vec3f(r + c, 0, 0);
    }
  }
  TestNormalcomputer normal_computer(image, 2, 2, 2, 0.1);
  Float3Image image_border = normal_computer.points_image_border();
  EXPECT_EQ(14, image_border.rows);
  EXPECT_EQ(14, image_border.cols);
  EXPECT_EQ(2, image_border.at<cv::Vec3f>(0, 0)[0]);
  EXPECT_EQ(1, image_border.at<cv::Vec3f>(0, 1)[0]);
  EXPECT_EQ(1, image_border.at<cv::Vec3f>(1, 0)[0]);
  EXPECT_EQ(0, image_border.at<cv::Vec3f>(1, 1)[0]);

  EXPECT_EQ(16, image_border.at<cv::Vec3f>(13, 13)[0]);
  EXPECT_EQ(17, image_border.at<cv::Vec3f>(12, 13)[0]);
  EXPECT_EQ(17, image_border.at<cv::Vec3f>(13, 12)[0]);
  EXPECT_EQ(18, image_border.at<cv::Vec3f>(12, 12)[0]);
}
