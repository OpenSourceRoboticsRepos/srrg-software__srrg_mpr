#pragma once

#include <Eigen/Geometry>
#include <Eigen/StdVector>

namespace srrg_projective_icp {
  
  struct PDPIterationStats {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Isometry3f T = Eigen::Isometry3f::Identity();
    float chi = 0;
    int num_inliers = 0;
  };

  struct PDPLevelStats {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int rows = 0;
    int cols = 0;
    int cloud_size = 0;
    double time_projections = 0;
    double time_linearize = 0;
    std::vector<PDPIterationStats, Eigen::aligned_allocator<PDPIterationStats> > iterations;
  };

  struct  PDPStats: public std::vector<PDPLevelStats, Eigen::aligned_allocator<PDPLevelStats> > {
    double time_pyramid = 0;
    double timeProjections() const;
    double timeLinearize() const;
  };
  
}
