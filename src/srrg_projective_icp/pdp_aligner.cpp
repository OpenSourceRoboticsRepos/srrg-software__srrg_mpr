#include "pdp_aligner.h"

#include <srrg_nicp/depth_utils.h>

#include <thread>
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

  _level_parameters.clear();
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

  for (const auto& level_param : _level_parameters) {
    float camera_scaling = 1. / level_param.scale;
    _projector->pushState();
    _projector->setImageSize(camera_scaling * rows, camera_scaling * cols);
    _projector->scaleCamera(camera_scaling);

    _solver->setStaticModel(&_static_cloud);
    _solver->setMovingModel(&_moving_cloud);
    int iteration = 0;
    float old_error = 1e8f;
    float diff = 1e8f;
    bool converged = false;
    while (iteration < level_param.iterations && !converged) {
      iteration++;
      diff = fabs(_solver->error() - old_error);
      converged = diff < _threshold;
      old_error = _solver->error();
      callTriggers(BaseAligner::Iteration);
      _solver->oneRound();
      callTriggers(BaseAligner::Optimization);
    }
    fprintf(
        stderr,
        "[INFO]: scale: 1/%d\titers: %d\tdelta error: %f\tconverge: '%s'\n",
        level_param.scale, iteration, diff, converged ? "true" : "false");
    _projector->popState();
  }
  _prev_transform = _solver->T();
}

void PDPAligner::addLevelParam(const LevelParameters& level_param) {
  _level_parameters.push_back(level_param);
}

}  // namespace srrg_projective_icp
