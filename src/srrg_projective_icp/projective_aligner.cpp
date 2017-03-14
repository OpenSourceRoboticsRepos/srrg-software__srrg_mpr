#include "projective_aligner.h"

namespace srrg_projective_icp {

using NicpAligner = srrg_nicp::ProjectiveAligner;
using srrg_core_map::Cloud;

ProjectiveAligner::ProjectiveAligner(PDPProjector* pdp_projector_ptr)
    : NicpAligner(pdp_projector_ptr) {
  // TODO(igor): create _solver here when it becomes a pointer
  _solver.setMaxError(.0001);
  _solver.setDamping(100);
  _solver.setGICP(false);
  _iterations = 10;
}

ProjectiveAligner::~ProjectiveAligner() {}

void ProjectiveAligner::setReferenceImages(const RawDepthImage& ref_depth_image,
                                           const RGBImage& ref_color_image) {
  _ref_cloud = Cloud();
  _projector->unproject(_ref_cloud, ref_depth_image, ref_color_image);
  _solver.setReferenceModel(&_ref_cloud);
}

void ProjectiveAligner::setCurrentImages(const RawDepthImage& curr_depth_image,
                                         const RGBImage& curr_color_image) {
  _curr_cloud = Cloud();
  _projector->unproject(_curr_cloud, curr_depth_image, curr_color_image);
  _solver.setReferenceModel(&_curr_cloud);
}

void ProjectiveAligner::align(
    const Eigen::Isometry3f& initial_guess,
    const srrg_core::Matrix6f& initial_guess_information) {
  // implementation to follow
}

}  // namespace srrg_projective_icp
