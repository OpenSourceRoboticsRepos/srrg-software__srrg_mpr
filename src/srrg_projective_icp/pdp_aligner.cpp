#include "pdp_aligner.h"

#include <srrg_nicp/depth_utils.h>

#include <vector>

namespace srrg_projective_icp {

using srrg_nicp::ProjectiveAligner;
using srrg_core_map::Cloud;
using srrg_nicp::shrinkDepth;

PDPAligner::PDPAligner(const PDPProjector::Ptr pdp_projector_ptr,
                       bool show_solver_images)
    : ProjectiveAligner(pdp_projector_ptr.get()),
      _projector_shared_ptr(pdp_projector_ptr) {
  _solver = new PDPSolver(_projector_shared_ptr, show_solver_images);
  _solver->setMaxError(.0001);
  _solver->setDamping(100);
  _iterations = 100;
}

PDPAligner::~PDPAligner() {}

void PDPAligner::setMovingImages(const RawDepthImage& moving_depth,
                                 const RGBImage& moving_color) {
  _moving_cloud = Cloud();
  _projector->unproject(_moving_cloud, moving_depth, moving_color);
}

void PDPAligner::setStaticImages(const RawDepthImage& static_depth,
                                 const RGBImage& static_color) {
  _static_cloud = Cloud();
  _projector->unproject(_static_cloud, static_depth, static_color);
}

void PDPAligner::align(const Eigen::Isometry3f& initial_guess,
                       const srrg_core::Matrix6f& initial_guess_information) {
  int rows = _projector->imageRows();
  int cols = _projector->imageCols();

  if (initial_guess_information == Matrix6f::Zero()) {
    _solver->setT(initial_guess);
  } else {
    _solver->setT(initial_guess, initial_guess_information);
  }
  callTriggers(BaseAligner::Initialized);

  float prev_error = 0.0f;

  std::vector<float> scales = {{1. / 16, 1. / 8, 1. / 2}};
  for (auto scale : scales) {
    // save the state of the projector
    _projector->pushState();
    _projector->setImageSize(scale * rows, scale * cols);
    _projector->scaleCamera(scale);

    // Set clouds that must be aligned. Done here because we need to use the
    // projector which uses the correct scaling parameter.
    _solver->setStaticModel(&_static_cloud);
    _solver->setMovingModel(&_moving_cloud);

    bool _converged = false;
    int iterations = 0;
    while (!_converged) {
      iterations++;
      callTriggers(BaseAligner::Iteration);
      _solver->oneRound();
      // fprintf(stderr, "inliers: %f\n", _solver->error());
      float de = 100 * (_solver->error() - prev_error) / _solver->error();
      // fprintf(stderr, "error changed by: %f%%\n", de);
      prev_error = _solver->error();
      callTriggers(BaseAligner::Optimization);
      if (de < 0 && fabs(de) < 0.01f) { _converged = true; }
    }
    fprintf(stderr, "scale %f converged in %d iterations\n", scale, iterations);
    _projector->popState();
  }
}

}  // namespace srrg_projective_icp
