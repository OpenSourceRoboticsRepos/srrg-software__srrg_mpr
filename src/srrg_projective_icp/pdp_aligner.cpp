#include "pdp_aligner.h"

#include <srrg_nicp/depth_utils.h>

#include <vector>

namespace srrg_projective_icp {

using srrg_nicp::ProjectiveAligner;
using srrg_core_map::Cloud;
using srrg_nicp::shrinkDepth;

PDPAligner::PDPAligner(const PDPProjector::Ptr pdp_projector_ptr)
    : ProjectiveAligner(pdp_projector_ptr.get()),
      _projector_shared_ptr(pdp_projector_ptr) {
  _solver = new PDPSolver(_projector_shared_ptr);
  _solver->setMaxError(.0001);
  _solver->setDamping(100);
  _iterations = 10;
}

PDPAligner::~PDPAligner() {}

void PDPAligner::setMovingImages(const RawDepthImage& moving_depth,
                                 const RGBImage& moving_color) {
  _moving_cloud = Cloud();
  _projector->unproject(_moving_cloud, moving_depth, moving_color);
  // _solver->setMovingModel(&_moving_cloud);
}

void PDPAligner::setStaticImages(const RawDepthImage& static_depth,
                                 const RGBImage& static_color) {
  _static_cloud = Cloud();
  _projector->unproject(_static_cloud, static_depth, static_color);
  // _solver->setStaticModel(&_static_cloud);
}

void PDPAligner::align(const Eigen::Isometry3f& initial_guess,
                       const srrg_core::Matrix6f& initial_guess_information) {
  int rows = _projector->imageRows();
  int cols = _projector->imageCols();

  Matrix6f info;
  info.setIdentity();
  info *= 10;

  if (initial_guess_information == Matrix6f::Zero()) {
    _solver->setT(initial_guess);
  } else {
    _solver->setT(initial_guess, initial_guess_information);
  }
  callTriggers(BaseAligner::Initialized);

  // save the state of the projector
  float scale = 0.25f;
  int iterations = 20;
  _projector->pushState();
  _projector->setImageSize(scale * rows, scale * cols);
  _projector->scaleCamera(scale);

  // Set clouds that must be aligned. Done here because we need to use the
  // projector which uses the correct scaling parameter.
  _solver->setMovingModel(&_moving_cloud);
  _solver->setStaticModel(&_static_cloud);

  for (int i = 0; i < iterations; i++) {
    callTriggers(BaseAligner::Iteration);
    _solver->oneRound();
    callTriggers(BaseAligner::Optimization);
  }
  _projector->popState();
}

}  // namespace srrg_projective_icp
