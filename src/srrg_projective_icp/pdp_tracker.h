#pragma once

#include <srrg_core_map_viewers/cloud_viewer.h>
#include <srrg_nicp/depth_utils.h>
#include <srrg_nicp/pinhole_projector.h>

#include "srrg_projective_icp/p3p_camera.h"
#include "srrg_projective_icp/pdp_defs.h"
#include "srrg_projective_icp/pdp_projector.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/points_utils.h"
#include "srrg_projective_icp/timer.h"

#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace srrg_projective_icp {

class PDPTracker : public srrg_core_map_gui::CloudViewer {
  using Cloud = srrg_core_map::Cloud;
  using Timer = time_utils::Timer;
  using NamePairsT = std::vector<std::pair<std::string, std::string>>;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  PDPTracker(PDPProjector *pinhole_projector_ptr,
             const NamePairsT &name_pairs) {
    _name_pairs = name_pairs;

    _solver.setKernelThreshold(10000);

    _projector = pinhole_projector_ptr;

    _names_idx = 1;  // we just read the first pair
    const std::string &color_image_name = name_pairs.front().first;
    const std::string &depth_image_name = name_pairs.front().second;
    cv::Mat color_image = cv::imread(color_image_name, 1);
    cv::Mat depth_image = cv::imread(depth_image_name, CV_LOAD_IMAGE_UNCHANGED);
    depth_image /= 5;

    // fill reference depth image and normals
    _scene.reset(new Cloud);
    _projector->unproject(*_scene, depth_image, color_image);
    _solver.updateRef(*_projector, *_scene);

    this->addCloud(_scene.get());
  }

  // intercept key
  void keyPressEvent(QKeyEvent *e) override {
    if (e->key() == Qt::Key_N) {
      align_new_cloud(_names_idx++);
      return;
    }
    CloudViewer::keyPressEvent(e);
  }

  Eigen::Isometry3f align_new_cloud(int name_idx) {
    const std::string &color_image_name = _name_pairs[name_idx].first;
    const std::string &depth_image_name = _name_pairs[name_idx].second;
    cv::Mat new_color = cv::imread(color_image_name, 1);
    cv::Mat new_depth = cv::imread(depth_image_name, CV_LOAD_IMAGE_UNCHANGED);
    new_depth /= 5;
    fprintf(stderr, "aligning %s\n", depth_image_name.c_str());

    Cloud new_cloud;
    _projector->unproject(new_cloud, new_depth, new_color);
    Eigen::Isometry3f old_transform = _world_to_camera_pose;
    new_cloud.transformInPlace(_world_to_camera_pose);

    this->addCloud(&new_cloud);

    float transform_norm = 1000.0f;
    while (transform_norm > 0.0001f) {
      _solver.updateCurrent(*_projector, new_cloud, _world_to_camera_pose);
      Timer timer;
      Eigen::Isometry3f incremental_transform = _solver.oneRound(false);
      std::cerr << "T: \n" << incremental_transform.matrix() << std::endl;
      fprintf(stderr, "solver took %lu ms\n", timer.measure());

      // move the new cloud
      _world_to_camera_pose = incremental_transform * _world_to_camera_pose;
      _clouds[&new_cloud] = _world_to_camera_pose;
      updateGL();

      // check if we need to stop
      transform_norm = incremental_transform.translation().norm();
      fprintf(stderr, "norm is: %f\n", transform_norm);
    }
    // transform the new cloud with the transform it has received
    new_cloud.transformInPlace(old_transform.inverse() * _world_to_camera_pose);
    _scene->add(new_cloud);
    this->eraseCloud(&new_cloud);
    updateGL();

    // update scene projection for further iterations
    _solver.updateRef(*_projector, *_scene);
    return _world_to_camera_pose;
  }

  PDPSolver _solver;

  std::unique_ptr<Cloud> _scene;

  PDPProjector *_projector = nullptr;

  Eigen::Matrix3f _camera_matrix;

  Eigen::Isometry3f _world_to_camera_pose = Eigen::Isometry3f::Identity();

  int _names_idx = 0;
  NamePairsT _name_pairs;
};

}  // namespace srrg_projective_icp
