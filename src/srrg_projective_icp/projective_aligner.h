#pragma once

#include <srrg_nicp/base_aligner.h>

#include <fstream>

#include "./pdp_solver.h"

namespace srrg_projective_icp {

class ProjectiveAligner : public srrg_nicp::BaseAligner {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  ProjectiveAligner();
  virtual ~ProjectiveAligner();

  void align(
      const Eigen::Isometry3f& initial_guess = Eigen::Isometry3f::Identity(),
      const srrg_core::Matrix6f& initial_guess_information =
          srrg_core::Matrix6f::Zero());
  inline int iterations() const { return _iterations; }
  inline void setIterations(int i) { _iterations = i; }

 protected:
  int _iterations;
};
}
