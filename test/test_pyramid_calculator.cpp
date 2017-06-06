#include <gtest/gtest.h>

#include "srrg_projective_icp/pyramid_calculator.h"
#include <memory>

using namespace srrg_projective_icp;
using namespace srrg_core;

PyramidCalculator makePyramidCalculator(int depth_value, int color_value) {
  Eigen::Matrix3f K;
  // clang-format off
  K <<
    285.171, 0, 160,
    0, 285.171, 120,
    0, 0, 1;
  // clang-format on
  // create a new pyramid calculator
  PyramidCalculator calculator;
  int cols = 320;
  int rows = 240;
  RawDepthImage depth_image(rows, cols);
  depth_image.setTo(depth_value);
  RGBImage rgb_image(rows, cols);
  rgb_image.setTo(cv::Vec3b(color_value, color_value, color_value));
  calculator.setCameraMatrix(K);
  calculator.setImages(depth_image, rgb_image);
  return calculator;
}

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
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  EXPECT_EQ(1, pyramid_calculator.fullImageVector().size());
  EXPECT_EQ(1, pyramid_calculator.cameraMatrixVector().size());
  EXPECT_EQ(1, pyramid_calculator.fullImageDerivativeRowVector().size());
  EXPECT_EQ(1, pyramid_calculator.fullImageDerivativeColVector().size());
}

TEST(PyramidCalculatorTest, SimpleContentCheckBeforeCompute) {
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  Float5ImageVector images = pyramid_calculator.fullImageVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "color row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleRowDerivativeCheckBeforeCompute) {
  float eps = std::numeric_limits<float>::epsilon();
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeRowVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_NEAR(0, pixel[0], eps) << "color row " << r << " col " << c;
      ASSERT_NEAR(0, pixel[1], eps) << "depth row " << r << " col " << c;
      ASSERT_NEAR(0, pixel[2], eps) << "normal x row " << r << " col " << c;
      ASSERT_NEAR(0, pixel[3], eps) << "normal y row " << r << " col " << c;
      ASSERT_NEAR(0, pixel[4], eps) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleColDerivativeCheckBeforeCompute) {
  float eps = std::numeric_limits<float>::epsilon();
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeRowVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "color row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleContentCheckAfterCompute) {
  float eps = std::numeric_limits<float>::epsilon();
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      float exp_depth = depth / 1000.0f;
      ASSERT_NEAR(color / 255.0f, pixel[0], eps) << "intensity"
                                                 << " r: " << r << " c: " << c;
      ASSERT_EQ(exp_depth, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(-1, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleRowDerivativeCheck) {
  float eps = std::numeric_limits<float>::epsilon();
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeRowVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "color row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, SimpleColDerivativeCheck) {
  float eps = std::numeric_limits<float>::epsilon();
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeColVector();
  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);
  for (int r = 0; r < images[0].rows; ++r) {
    for (int c = 0; c < images[0].cols; ++c) {
      Vec5f pixel = images[0].at<Vec5f>(r, c);
      ASSERT_EQ(0, pixel[0]) << "color row " << r << " col " << c;
      ASSERT_EQ(0, pixel[1]) << "depth row " << r << " col " << c;
      ASSERT_EQ(0, pixel[2]) << "normal x row " << r << " col " << c;
      ASSERT_EQ(0, pixel[3]) << "normal y row " << r << " col " << c;
      ASSERT_EQ(0, pixel[4]) << "normal z row " << r << " col " << c;
    }
  }
}

TEST(PyramidCalculatorTest, ConstantScaling) {
  float eps = std::numeric_limits<float>::epsilon();
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.addLevelParameter(2, 1);
  pyramid_calculator.addLevelParameter(4, 1);
  pyramid_calculator.addLevelParameter(8, 1);
  pyramid_calculator.addLevelParameter(16, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageVector();
  EXPECT_EQ(5, images.size());

  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);

  EXPECT_EQ(120, images[1].rows);
  EXPECT_EQ(160, images[1].cols);

  EXPECT_EQ(60, images[2].rows);
  EXPECT_EQ(80, images[2].cols);

  EXPECT_EQ(30, images[3].rows);
  EXPECT_EQ(40, images[3].cols);

  EXPECT_EQ(15, images[4].rows);
  EXPECT_EQ(20, images[4].cols);
  float expected_depth = depth / 1000.0f;
  for (const auto& image : images) {
    for (int r = 0; r < image.rows; ++r) {
      for (int c = 0; c < image.cols; ++c) {
        Vec5f pixel = image.at<Vec5f>(r, c);
        ASSERT_NEAR(color / 255.0f, pixel[0], eps) << "intensity:"
                                                   << " rows: " << image.rows
                                                   << "r:" << r << " c:" << c;
        ASSERT_EQ(expected_depth, pixel[1]) << "depth:"
                                            << " rows: " << image.rows
                                            << "r:" << r << " c:" << c;
        ASSERT_EQ(0, pixel[2]) << "normal x:"
                               << " rows: " << image.rows << "r:" << r
                               << " c:" << c;
        ASSERT_EQ(0, pixel[3]) << "normal y:"
                               << " rows: " << image.rows << "r:" << r
                               << " c:" << c;
        ASSERT_EQ(-1, pixel[4]) << "normal z:"
                                << " rows: " << image.rows << "r:" << r
                                << " c:" << c;
      }
    }
  }
}

TEST(PyramidCalculatorTest, ConstantScalingDerivatives) {
  const int depth = 100;
  const int color = 50;
  auto pyramid_calculator = makePyramidCalculator(depth, color);
  pyramid_calculator.addLevelParameter(1, 1);
  pyramid_calculator.addLevelParameter(2, 1);
  pyramid_calculator.addLevelParameter(4, 1);
  pyramid_calculator.addLevelParameter(8, 1);
  pyramid_calculator.addLevelParameter(16, 1);
  pyramid_calculator.prepareContainers();
  pyramid_calculator.compute();
  Float5ImageVector images = pyramid_calculator.fullImageDerivativeColVector();
  EXPECT_EQ(5, images.size());

  EXPECT_EQ(240, images[0].rows);
  EXPECT_EQ(320, images[0].cols);

  EXPECT_EQ(120, images[1].rows);
  EXPECT_EQ(160, images[1].cols);

  EXPECT_EQ(60, images[2].rows);
  EXPECT_EQ(80, images[2].cols);

  EXPECT_EQ(30, images[3].rows);
  EXPECT_EQ(40, images[3].cols);

  EXPECT_EQ(15, images[4].rows);
  EXPECT_EQ(20, images[4].cols);
  for (const auto& image : images) {
    for (int r = 0; r < image.rows; ++r) {
      for (int c = 0; c < image.cols; ++c) {
        Vec5f pixel = image.at<Vec5f>(r, c);
        ASSERT_EQ(0, pixel[0]) << "intensity derivative:"
                               << " rows: " << image.rows << "r:" << r
                               << " c:" << c;
        ASSERT_EQ(0, pixel[1]) << "depth derivative:"
                               << " rows: " << image.rows << "r:" << r
                               << " c:" << c;
        ASSERT_EQ(0, pixel[2]) << "normal x derivative:"
                               << " rows: " << image.rows << "r:" << r
                               << " c:" << c;
        ASSERT_EQ(0, pixel[3]) << "normal y derivative:"
                               << " rows: " << image.rows << "r:" << r
                               << " c:" << c;
        ASSERT_EQ(0, pixel[4]) << "normal z derivative:"
                               << " rows: " << image.rows << "r:" << r
                               << " c:" << c;
      }
    }
  }
}
