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

void PDPAligner::setCurrentModel(const srrg_core_map::Cloud* cloud) {
  _moving_cloud = *cloud;
}

void PDPAligner::setReferenceModel(const srrg_core_map::Cloud* cloud) {
  _static_cloud = *cloud;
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

  // std::vector<float> scales = {{1. / 32, 1. / 8}};
  // for (auto scale : scales) {
  //   // save the state of the projector
  //   _projector->pushState();
  //   _projector->setImageSize(scale * rows, scale * cols);
  //   _projector->scaleCamera(scale);

  //   // Set clouds that must be aligned. Done here because we need to use the
  //   // projector which uses the correct scaling parameter.
  //   _solver->setStaticModel(&_static_cloud);
  //   _solver->setMovingModel(&_moving_cloud);

  //   bool _converged = false;
  //   for (int i = 0; i < _iterations; ++i) {
  //     callTriggers(BaseAligner::Iteration);
  //     _solver->oneRound();
  //     callTriggers(BaseAligner::Optimization);
  //   }
  //   _projector->popState();
  // }

  bool termination_criterion = false;
  float camera_scaling = 1. / 32;
  float max_camera_scaling = 1. / 4;
  int max_iterations = 15;
  float old_error = 1e8;
  float threshold = 5.f;
  while (!termination_criterion) {
    _projector->pushState();
    _projector->setImageSize(camera_scaling * rows, camera_scaling * cols);
    _projector->scaleCamera(camera_scaling);

    _solver->setStaticModel(&_static_cloud);
    _solver->setMovingModel(&_moving_cloud);
    int iteration = 0;
    old_error = 1e8;
    while (fabs(_solver->error() - old_error) > threshold &&
           iteration < max_iterations) {
      iteration++;
      // printf("it #%d\n", iteration);
      // fflush(stdout);
      old_error = _solver->error();
      callTriggers(BaseAligner::Iteration);
      _solver->oneRound();
      callTriggers(BaseAligner::Optimization);
    }
    camera_scaling *= 2;
    if (camera_scaling > max_camera_scaling) termination_criterion = true;

    _projector->popState();
  }
}

}  // namespace srrg_projective_icp
