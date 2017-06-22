#include "cloud_sparsifier.h"
#include <srrg_system_utils/system_utils.h>

using namespace std;
using namespace srrg_core;

namespace srrg_projective_icp {

using Cloud = srrg_core::Cloud3D;

CloudSparsifier::CloudSparsifier() {
  _projector = nullptr;
  _preparation_done = false;
  _camera_matrix = Eigen::Matrix3f::Identity();
  _camera_info = 0;
  _rows = 0;
  _cols = 0;
}

void CloudSparsifier::prepareContainers() {
  if (_preparation_done) return;
  if (!_level_parameters_vector.size() || !_cloud.size() ||
      _camera_matrix == Eigen::Matrix3f::Identity())
    throw std::runtime_error("unable to prepare CloudSparsifier containers!");

  _camera_info = new PinholeCameraInfo();
  _camera_info->setCameraMatrix(_camera_matrix);
  _camera_info->setDepthScale(1.f);  // we want meters

  _projector = new PinholeProjector();
  _projector->setCameraInfo(_camera_info);

  _preparation_done = true;
}

void CloudSparsifier::shrinkOnIndices(Cloud& cloud, IntImage& indices) {
  int k = 0;
  for (int r = 0; r < indices.rows; ++r) {
    const int* index_ptr = indices.ptr<int>(r);
    for (int c = 0; c < indices.cols; ++c) {
      const int idx = index_ptr[c];
      if (idx < 0) continue;
      cloud[k] = cloud[idx];
      k++;
    }
  }
  cloud.resize(k);
}

void CloudSparsifier::compute() {
  prepareContainers();
  if (_rows == 0 || _cols == 0)
    throw std::runtime_error("You forgot to setup rows and cols, burp");

  _clouds_vector.clear();

  Cloud pruned_cloud = _cloud;
  // from here on the scaling HAS TO be from highest resolution to lowest
  // since the pruned_cloud will be reused step by step

  for (const auto& level_param : _level_parameters_vector) {
    // HACK. add a small number to avoid holes in the projection. The sparce
    // cloud has only the points that fall into the pixels of the scaled down
    // image. When we move the cloud around, we get pixels that have no point
    // projecting into them.
    float camera_scaling = 1.0f / level_param.scale + 0.2f;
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

    _clouds_vector.push_back(pruned_cloud);

    _projector->popState();
  }
  fprintf(stderr, "size: %lu\n", _clouds_vector.size());
}

}  // namespace srrg_projective_icp
