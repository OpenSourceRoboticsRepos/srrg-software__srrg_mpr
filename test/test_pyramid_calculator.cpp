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
