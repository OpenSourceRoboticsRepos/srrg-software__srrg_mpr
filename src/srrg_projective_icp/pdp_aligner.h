#pragma once

#include <srrg_nicp/projective_aligner.h>

#include <fstream>
#include <memory>

#include "./pdp_solver.h"

namespace srrg_projective_icp {

class PDPAligner : public srrg_nicp::ProjectiveAligner {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  using Ptr = std::shared_ptr<PDPAligner>;

  explicit PDPAligner(const PDPProjector::Ptr pdp_projector_ptr,
                      bool show_solver_images = false);
  virtual ~PDPAligner();

  void setMovingImages(const RawDepthImage& ref_depth_image,
                       const RGBImage& ref_color_image);

  void setStaticImages(const RawDepthImage& curr_depth_image,
                       const RGBImage& curr_color_image);

  void setCurrentModel(const srrg_core_map::Cloud* cloud) override;
  void setReferenceModel(const srrg_core_map::Cloud* cloud) override;

  void addLevelParam(const LevelParameters& level_param);

  void align(
      const Eigen::Isometry3f& initial_guess = Eigen::Isometry3f::Identity(),
      const srrg_core::Matrix6f& initial_guess_information =
          srrg_core::Matrix6f::Zero()) override;
  inline int iterations() const { return _iterations; }
  inline void setIterations(int i) { _iterations = i; }

  inline float threshold() const { return _threshold; }
  inline void setThreshold(float threshold) { _threshold = threshold; }

  inline srrg_nicp::BaseProjector& projector() { return *_projector; }

 protected:
  int _iterations;

  float _threshold = 1.0f;

  // we will store a shared pointer here to make sure nobody deletes our
  // projector while we are using it. This should actually be in the
  // nicp::PDPAligner, but I don't want to change everything there.
  PDPProjector::Ptr _projector_shared_ptr = nullptr;

  // we need to store these here because no other class in the hierarchy uses
  // shared pointers to enable sharing of the data.
  srrg_core_map::Cloud _moving_cloud;
  srrg_core_map::Cloud _static_cloud;

  Eigen::Isometry3f _prev_transform = Eigen::Isometry3f::Identity();
};

}  // namespace srrg_projective_icp
