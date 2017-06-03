#include "cloud_sparsifier.h"
#include <srrg_system_utils/system_utils.h>

using namespace std;

using namespace srrg_core;  // har har har

namespace srrg_projective_icp {

  using Cloud=srrg_core::Cloud3D;
  
CloudSparsifier::CloudSparsifier() {
  _preparation_done = false;
  _projector = 0;
  _camera_matrix = Eigen::Matrix3f::Identity();
  _camera_info = 0;
  _rows = 0;
  _cols = 0;
}

void CloudSparsifier::prepareContainers() {
  if (_preparation_done) return;
  if (!_level_parameters_vector.size() || !_cloud.size() ||
      _camera_matrix == Eigen::Matrix3f::Identity())
    throw std::runtime_error(
        "unable to prepare CloudSparsifier containers!\nbring us the girl, and "
        "wipe away the debt");

  _camera_info = new PinholeCameraInfo();
  _camera_info->setCameraMatrix(_camera_matrix);
  _camera_info->setDepthScale(1.f);  // we want meters

  _projector = new PinholeProjector();
  _projector->setCameraInfo(_camera_info);

  _clouds_vector.resize(_level_parameters_vector.size());
  _preparation_done = true;
}

void CloudSparsifier::shrinkOnIndices(Cloud& cloud, IntImage& indices) {
  int k = 0;
  std::sort((int*)indices.data,
            (int*)(indices.data + indices.rows * indices.cols));
  for (int r = 0; r < indices.rows; ++r) {
    const int* index_ptr = indices.ptr<int>(r);
    for (int c = 0; c < indices.cols; ++c, ++index_ptr) {
      const int idx = *index_ptr;
      if (idx < 0) continue;
      cloud[k] = cloud[idx];
      k++;
    }
  }
  cloud.resize(k);
}

void CloudSparsifier::compute() {
  double start_time = getTime();

  prepareContainers();

  if (_clouds_vector.size() != _level_parameters_vector.size())
    throw std::runtime_error(
        "in CloudSparsifier::compute clouds_vector size does not match "
        "level_parameter_vector size\nI'm a creep, I'm a weirdo");
  if (_rows == 0 || _cols == 0)
    throw std::runtime_error("You forgot to setup rows and cols, burp");

  Cloud pruned_cloud = _cloud;
  // from here on the scaling HAS TO be from highest resolution to lowest
  // since the pruned_cloud will be reused step by step

  CloudsVector::iterator cloud_vec_it = _clouds_vector.begin();
  LevelParametersVector::iterator lev_par_it = _level_parameters_vector.begin();
  for (; cloud_vec_it != _clouds_vector.end(); ++cloud_vec_it, ++lev_par_it) {
    const LevelParameters& level_param = (*lev_par_it);
    float camera_scaling = 1. / level_param.scale;
    _projector->pushState();
    _projector->setImageSize(camera_scaling * _rows, camera_scaling * _cols);
    _projector->scaleCamera(camera_scaling);

    // here we should project with the scaled projector
    // call the shrinkOnIndices, and unproject to obtain
    // sparser clouds to be stored in CloudsVector
    FloatImage zbuffer;
    IntImage indices;
    _projector->project(zbuffer, indices, Eigen::Isometry3f::Identity(),
                        pruned_cloud);
    shrinkOnIndices(pruned_cloud, indices);

    (*cloud_vec_it) = new Cloud(pruned_cloud);

    _projector->popState();
  }
  double total_time = getTime() - start_time;
  //cerr << "il tenpo: " << total_time << " anale" << endl;
}
}
