#include "projective_aligner.h"

namespace srrg_projective_icp {

ProjectiveAligner::ProjectiveAligner() {
  _solver.setMaxError(.01);
  _solver.setDamping(100);
  _solver.setGICP(false);
  _iterations = 10;
}

ProjectiveAligner::~ProjectiveAligner() {}

void ProjectiveAligner::align(
    const Eigen::Isometry3f& initial_guess,
    const srrg_core::Matrix6f& initial_guess_information) {
  // implementation
}

}  // namespace srrg_projective_icp
