#pragma once
#include <srrg_types/defs.h>
#include "defs.h"

namespace srrg_mpr {

  struct BaseParameters {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    virtual const void print() const = 0;    
    bool verbose = false;
  };

  struct SolverParameters : public BaseParameters {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    float damping = 1.;
    float omega_intensity = 1.;
    float omega_depth = 1.;
    float omega_normals = 1.;
    float depth_error_rejection_threshold = 0.25;
    float kernel_chi_threshold = 1.;
    const void print() const override;
  };

  struct AlignerParameters : public BaseParameters {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    std::vector<int> levels_iterations;
    int hysteresis_size = 3;
    const void print() const override;
  };

  struct PyramidGeneratorParameters : public BaseParameters {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    int rows = 0;
    int cols = 0;
    Eigen::Matrix3f camera_matrix = Eigen::Matrix3f::Identity();
    Eigen::Isometry3f sensor_offset = Eigen::Isometry3f::Identity();
    float min_depth = 0.3;
    float max_depth = 10.;
    int normals_cross_region_range_col = 3;
    int normals_cross_region_range_row = 3;
    int normals_scaled_blur_multiplier = 1;
    float normals_max_endpoint_distance = 0.3;
    int normals_blur_region_size = 3;
    float intensity_derivative_threshold = 10;
    float depth_derivative_threshold = 0.5;
    float normals_derivative_threshold = 0.1;
    FilterPolicy intensity_policy = Ignore;
    FilterPolicy depth_policy = Suppress;
    FilterPolicy normals_policy = Clamp;
    CameraType camera_type = CameraType::Pinhole;
    std::vector<std::pair<int, int> > scales;  // scaling for rows and cols
    const void print() const override;
  };

  struct TrackerParameters : BaseParameters {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    float keyframe_max_translation = 0.1;
    float keyframe_max_rotation = 0.1;
    const void print() const override;
  };
  
  
}
