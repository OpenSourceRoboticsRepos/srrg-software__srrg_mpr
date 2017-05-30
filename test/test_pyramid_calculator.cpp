#include <gtest/gtest.h>

#include "srrg_projective_icp/pyramid_calculator.h"

using namespace srrg_projective_icp;

TEST(PyramidCalculatorTest, Init) {
  PyramidCalculator pyramid_calculator;
  EXPECT_FALSE(pyramid_calculator.valid());
}
