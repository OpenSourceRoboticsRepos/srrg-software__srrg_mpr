#pragma once

#include <srrg_nicp/projective_aligner.h>

#include <fstream>
#include <memory>

#include "./pdp_solver.h"

namespace srrg_projective_icp {

class ProjectiveAligner : public srrg_nicp::ProjectiveAligner {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  explicit ProjectiveAligner(const PDPProjector::Ptr pdp_projector_ptr);
  virtual ~ProjectiveAligner();

  void setReferenceImages(const RawDepthImage& ref_depth_image,
                          const RGBImage& ref_color_image);

  void setCurrentImages(const RawDepthImage& curr_depth_image,
                        const RGBImage& curr_color_image);

  void align(
      const Eigen::Isometry3f& initial_guess = Eigen::Isometry3f::Identity(),
      const srrg_core::Matrix6f& initial_guess_information =
          srrg_core::Matrix6f::Zero()) override;
  inline int iterations() const { return _iterations; }
  inline void setIterations(int i) { _iterations = i; }

  inline srrg_nicp::BaseProjector& projector() { return *_projector; }

 protected:
  int _iterations;

  // we will store a shared pointer here to make sure nobody deletes out
  // projector while we are using it. This should actually be in the
  // nicp::ProjectiveAligner, but I don't want to change everything there.
  PDPProjector::Ptr _projector_shared_ptr = nullptr;

  // we need to store these here because no other class in the hierarchy uses
  // shared pointers to enable sharing of the data.
  srrg_core_map::Cloud _ref_cloud;
  srrg_core_map::Cloud _curr_cloud;
};

}  // namespace srrg_projective_icp
