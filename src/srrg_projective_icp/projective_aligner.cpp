#include "projective_aligner.h"

#include <srrg_nicp/depth_utils.h>

namespace srrg_projective_icp {

using NicpAligner = srrg_nicp::ProjectiveAligner;
using srrg_core_map::Cloud;
using srrg_nicp::shrinkDepth;

ProjectiveAligner::ProjectiveAligner(PDPProjector* pdp_projector_ptr)
    : NicpAligner(pdp_projector_ptr), _solver_ptr(new PDPSolver) {
  _solver_ptr->setMaxError(.0001);
  _solver_ptr->setDamping(100);
  // _solver_ptr->setGICP(false);
  _iterations = 10;
}

ProjectiveAligner::~ProjectiveAligner() {}

void ProjectiveAligner::setReferenceImages(const RawDepthImage& ref_depth_image,
                                           const RGBImage& ref_color_image) {
  _ref_cloud = Cloud();
  _projector->unproject(_ref_cloud, ref_depth_image, ref_color_image);
  _solver_ptr->setReferenceModel(&_ref_cloud);
}

void ProjectiveAligner::setCurrentImages(const RawDepthImage& curr_depth_image,
                                         const RGBImage& curr_color_image) {
  _curr_cloud = Cloud();
  _projector->unproject(_curr_cloud, curr_depth_image, curr_color_image);
  _solver_ptr->setReferenceModel(&_curr_cloud);
}

void ProjectiveAligner::align(
    const Eigen::Isometry3f& initial_guess,
    const srrg_core::Matrix6f& initial_guess_information) {
  // TODO(igor): this is a placeholder. It is not yet the code that is 100%
  // correct. The solver has to make use of current clouds and projector. We
  // should make sure that the points are projected as expected.
  //
  // TODO(igor): we are waiting here for solver to actually follow the
  // BaseSolver interface fully.
  if (!_solver.referenceModel()) {
    throw std::runtime_error(
        "ProjectiveAligner: align(), reference model not set");
  }
  if (!_solver.currentModel()) {
    throw std::runtime_error(
        "ProjectiveAligner: align(), current model not set");
  }

  if (!_level_parameters.size()) {
    throw std::runtime_error(
        "ProjectiveAligner: align(), no levels in the pool");
  }
  int rows = _projector->imageRows();
  int cols = _projector->imageCols();
  // the higher scale is 1
  _projector->pushState();
  int hrows = rows * _reference_canvas_scale;
  int hcols = cols * _reference_canvas_scale;
  _projector->setImageSize(hrows, hcols);
  _projector->scaleCamera(1);
  _projector->project(_reference_buffer_hres, _reference_indices_hres,
                      Eigen::Isometry3f::Identity(), *_solver.referenceModel());
  _projector->project(_current_buffer_hres, _current_indices_hres,
                      Eigen::Isometry3f::Identity(), *_solver.currentModel());
  _projector->popState();

  const Cloud* saved_reference = 0;
  if (_reference_compression_enabled) {
    _compressed_reference.reserve(hrows * hcols);
    _compressed_reference.resize(hrows * hcols);
    saved_reference = _solver.referenceModel();
  }

  std::vector<int> potentialReferenceIndices(hrows * hcols);
  size_t k = 0;
  for (int r = 0; r < _reference_indices_hres.rows; ++r) {
    int* ref_ptr = _reference_indices_hres.ptr<int>(r);
    for (int c = 0; c < _reference_indices_hres.cols; ++c, ++ref_ptr) {
      int& idx = *ref_ptr;
      if (idx < 0) continue;

      if (_reference_compression_enabled) {
        _compressed_reference[k] = saved_reference->at(idx);
        idx = k;
      }
      potentialReferenceIndices[k] = idx;
      k++;
    }
  }

  potentialReferenceIndices.resize(k);

  if (_reference_compression_enabled) {
    _compressed_reference.resize(k);
    _solver.setReferenceModel(&_compressed_reference);
  }
  _solver.setReferencePointsHint(potentialReferenceIndices);

  Matrix6f info;
  info.setIdentity();
  info *= 10;

  if (initial_guess_information == Matrix6f::Zero())
    _solver.setT(initial_guess);
  else {
    _solver.setT(initial_guess, initial_guess_information);
  }
  callTriggers(BaseAligner::Initialized);
  for (size_t g = 0; g < _level_parameters.size(); g++) {
    int scale = _level_parameters[g].scale;
    float registrationGain = 1. / scale;

    // save the state of the projector
    _projector->pushState();

    _projector->setImageSize(_reference_canvas_scale * registrationGain * rows,
                             _reference_canvas_scale * registrationGain * cols);
    _projector->scaleCamera(registrationGain);

    FloatImage scaled_ref_buffer, scaled_curr_buffer;
    IntImage scaled_ref_indices, scaled_curr_indices;
    shrinkDepth(scaled_ref_buffer, scaled_ref_indices, _reference_buffer_hres,
                _reference_indices_hres, scale);
    // cerr << " time: " << tCorr << endl;
    for (int i = 0; i < _level_parameters[g].iterations; i++) {
      callTriggers(BaseAligner::Iteration);

      // this is true at the last iteration of the last level
      bool computeStats = (i == _level_parameters[g].iterations - 1) &&
                          (g == _level_parameters.size() - 1);
      _solver.oneRound(computeStats);
      callTriggers(BaseAligner::Optimization);
    }

    // restore the k and rhe image size in the projector
    _projector->popState();
  }

  if (_reference_compression_enabled)
    _solver.setReferenceModel(saved_reference);

}

}  // namespace srrg_projective_icp
