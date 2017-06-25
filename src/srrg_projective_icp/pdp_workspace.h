#pragma once
#include <limits>
#include <iostream>
#include "pdp_pyramid_generator.h"
#include "srrg_types/vector_2d.h"

namespace srrg_projective_icp {

  using srrg_core::RichPoint3D;
  typedef Eigen::Matrix<float, 5, 1> Vector5f;
  typedef Eigen::Matrix<float, 2, 6> Matrix2_6f;
  typedef Eigen::Matrix<float, 5, 6> Matrix5_6f;
  typedef Eigen::Matrix<float, 5, 2> Matrix5_2f;
  using srrg_core::Matrix6f;
  using srrg_core::Vector6f;
  using srrg_core::Vec5f;

  // this is an entry for the occlusion workspace
  // it represents a pixel of the reprojected image
  // and contains some quantities that are used in the calculation of the jacobian
  struct WorkspaceEntry {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    WorkspaceEntry(const int index=-1,
		   const float intensity=0.f,
		   const float depth=std::numeric_limits<float>::max(),
		   const Eigen::Vector3f& point = Eigen::Vector3f::Zero(),
		   const Eigen::Vector3f& normal = Eigen::Vector3f::Zero(),
		   const Eigen::Vector3f& camera_point = Eigen::Vector3f::Zero(),
		   const Eigen::Vector2f& image_point = Eigen::Vector2f::Zero()) {
      this->index=index;
      this->depth=depth;
      this->intensity=intensity;
      this->point=point;
      this->normal=normal;
      this->camera_point=camera_point;
      this->image_point=image_point;
    }
    
    // sugar
    Vector5f  prediction() const {
      Vector5f pred;
      pred << intensity, depth, normal[0], normal[1], normal[2];
      return pred;
    }
    
    int index; //< index of projected point
    float intensity; //< intensity
    float depth; //< depth
    Eigen::Vector3f point; //< point after applying transform
    Eigen::Vector3f normal; //< normal after applying transform
    Eigen::Vector3f camera_point; //< point in camera coords before hom division 
    Eigen::Vector2f image_point; //< point in image coords 
  };

  typedef srrg_core::Vector2D <WorkspaceEntry, Eigen::aligned_allocator<WorkspaceEntry> >
  WorkspaceImage;
}
