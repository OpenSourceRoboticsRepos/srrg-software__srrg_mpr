#include <gtest/gtest.h>

#include "srrg_projective_icp/pyramid_calculator.h"

using namespace srrg_projective_icp;
using namespace srrg_core;

TEST(PyramidCalculatorTest, Init) {
  PyramidCalculator pyramid_calculator;
  EXPECT_FALSE(pyramid_calculator.valid());
}

TEST(PyramidCalculatorTest, FailCompute) {
  PyramidCalculator pyramid_calculator;
  try {
    pyramid_calculator.prepareContainers();
    FAIL();
  } catch (const std::runtime_error& error) {
    EXPECT_STREQ("Cannot prepare containers.", error.what());
  }
}

TEST(PyramidCalculatorTest, SimpleNumberOfImages) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  PyramidCalculator pyramid_calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  depth_image.setTo(100);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(100, 100, 100));
  pyramid_calculator.setCameraMatrix(K);
  pyramid_calculator.setImages(&depth_image, &rgb_image);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  EXPECT_EQ(1, pyramid_calculator.fullImageVector().size());
  EXPECT_EQ(1, pyramid_calculator.cameraMatrixVector().size());
  EXPECT_EQ(1, pyramid_calculator.fullImageDerivativeRowVector().size());
  EXPECT_EQ(1, pyramid_calculator.fullImageDerivativeColVector().size());
}

TEST(PyramidCalculatorTest, SimpleContentCheckBeforeCompute) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  PyramidCalculator pyramid_calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  const int constant_value = 100;
  depth_image.setTo(constant_value);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(100, 100, 100));
  pyramid_calculator.setCameraMatrix(K);
  pyramid_calculator.setImages(&depth_image, &rgb_image);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  Float5ImageVector images = pyramid_calculator.fullImageVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "rgb row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleRowDerivativeCheckBeforeCompute) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  PyramidCalculator pyramid_calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  const int constant_value = 100;
  depth_image.setTo(constant_value);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(100, 100, 100));
  pyramid_calculator.setCameraMatrix(K);
  pyramid_calculator.setImages(&depth_image, &rgb_image);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeRowVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "rgb row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleColDerivativeCheckBeforeCompute) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  PyramidCalculator pyramid_calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  const int constant_value = 100;
  depth_image.setTo(constant_value);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(100, 100, 100));
  pyramid_calculator.setCameraMatrix(K);
  pyramid_calculator.setImages(&depth_image, &rgb_image);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeRowVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "rgb row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}


TEST(PyramidCalculatorTest, SimpleContentCheckAfterCompute) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  PyramidCalculator pyramid_calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  const int constant_value = 100;
  depth_image.setTo(constant_value);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(100, 100, 100));
  pyramid_calculator.setCameraMatrix(K);
  pyramid_calculator.setImages(&depth_image, &rgb_image);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      float exp_depth = constant_value / 1000.0f;
      float exp_intensity = constant_value;
      ASSERT_EQ(exp_intensity, pixel[0]) << "rgb row " << r << " col " << c;
      ASSERT_EQ(exp_depth, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      if (r < 6 || r >= images[0].rows - 6 || c < 6 ||
          c >= images[0].cols - 6) {
        ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
      } else {
        ASSERT_EQ(-1, pixel[4]) << "normal z row " << r << " col " << c;
      }
    }
  }
}

TEST(PyramidCalculatorTest, SimpleRowDerivativeCheck) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  PyramidCalculator pyramid_calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  const int constant_value = 100;
  depth_image.setTo(constant_value);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(100, 100, 100));
  pyramid_calculator.setCameraMatrix(K);
  pyramid_calculator.setImages(&depth_image, &rgb_image);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeRowVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "rgb row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleColDerivativeCheck) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  PyramidCalculator pyramid_calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  const int constant_value = 100;
  depth_image.setTo(constant_value);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(100, 100, 100));
  pyramid_calculator.setCameraMatrix(K);
  pyramid_calculator.setImages(&depth_image, &rgb_image);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeColVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "rgb row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}
