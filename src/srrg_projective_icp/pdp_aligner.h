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

namespace srrg_projective_icp {

class PDPAlignerViewer : public srrg_core_map_gui::CloudViewer {
  using Cloud = srrg_core_map::Cloud;
  using Timer = time_utils::Timer;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  PDPAlignerViewer(PDPProjector *pinhole_projector_ptr,
                   const RawDepthImage &ref_depth_image,
                   const RawDepthImage &curr_depth_image,
                   const RGBImage &ref_color_image,
                   const RGBImage &curr_color_image,
                   const cv::Mat &ref_gray_image,
                   const cv::Mat &curr_gray_image) {
    _motion.setIdentity();
    _dt = 0.005;
    _dr = 0.005;

    _ref_cloud_ptr.reset(new Cloud);
    _curr_cloud_ptr.reset(new Cloud);

    _projector = pinhole_projector_ptr;

    ref_gray_image.convertTo(_ref_gray_image, CV_32F);

    // fill reference depth image and normals
    srrg_nicp::convert_16UC1_to_32FC1(_reference_depth_image, ref_depth_image);
    _projector->unproject(*_ref_cloud_ptr, ref_depth_image, ref_color_image);
    _ref_cv_normals = _projector->normals();

    _solver.setKernelThreshold(10000);
    _solver.init(_reference_depth_image, _ref_cv_normals, _ref_gray_image);

    this->addCloud(_ref_cloud_ptr.get());
    this->addCloud(_curr_cloud_ptr.get());
  }

  Vector4fVector CombinePointsWithGray(const Float3Image &points,
                                       const cv::Mat &gray) {
    Vector4fVector res;
    res.resize(points.rows * points.cols);
    int k = 0;
    for (int r = 0; r < points.rows; ++r) {
      for (int c = 0; c < points.cols; ++c) {
        const cv::Vec3f &point = points.at<cv::Vec3f>(r, c);
        float color = static_cast<float>(gray.at<uint8_t>(r, c));
        res[k++] = Eigen::Vector4f(point[0], point[1], point[2], color);
      }
    }
    return res;
  }

  Vector3fVector FromCvImage(const FloatImage &normals) {
    Vector3fVector res;
    res.resize(normals.rows * normals.cols);
    int k = 0;
    for (int r = 0; r < normals.rows; ++r) {
      for (int c = 0; c < normals.cols; ++c) {
        const cv::Vec3f &normal = normals.at<cv::Vec3f>(r, c);
        res[k++] = Eigen::Vector3f(normal[0], normal[1], normal[2]);
      }
    }
    return res;
  }

  Cloud *ref_cloud() { return _ref_cloud_ptr.get(); }
  Cloud *curr_cloud() { return _curr_cloud_ptr.get(); }

  void align() {
    _motion.setIdentity();
    _solver.updateCurrent(*_projector, *_curr_cloud_ptr, _world_to_camera_pose);

    Timer timer;
    auto incremental_transform = _solver.oneRound(false);
    _world_to_camera_pose = incremental_transform * _world_to_camera_pose;
    fprintf(stderr, "solver took %lu ms\n", timer.measure(Timer::Units::Milli));
    updateCamera();
  }

  void updateCamera() {
    _world_to_camera_pose = _motion * _world_to_camera_pose;

    Eigen::Isometry3f &reference_transform = _clouds[_ref_cloud_ptr.get()];
    reference_transform = _world_to_camera_pose.inverse();
    updateGL();
  }

  // intercept key
  void keyPressEvent(QKeyEvent *e) {
    if (e->key() == Qt::Key_X) {
      align();
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_I) {
      _motion.translation() = Eigen::Vector3f(0, 0, -_dt);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_J) {
      _motion.linear() = Ry(_dr);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_K) {
      _motion.translation() = Eigen::Vector3f(0, 0, _dt);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_L) {
      _motion.linear() = Ry(-_dr);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_C) {
      float scale = 0.5f;
      _projector->setImageSize(scale * _rows, scale * _cols);
      _projector->scaleCamera(scale);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_V) {
      float scale = 2.0f;
      _projector->setImageSize(scale * _rows, scale * _cols);
      _projector->scaleCamera(scale);
      updateCamera();
      return;
    }
    CloudViewer::keyPressEvent(e);
  }

  Eigen::Matrix3f _camera_matrix;
  int _rows;
  int _cols;
  float _dt;
  float _dr;
  Camera _cam;
  PDPSolver _solver;
  cv::Mat _depth_image_int, _moving_image_int;
  cv::Mat _ref_gray_image, _curr_gray_image;
  Vector4fVector _world_points;
  Vector3fVector _world_points_normals;
  FloatImage _reference_depth_image, _reference_color_image;
  Float3Image _ref_cv_normals;
  Vector4fVector _reference_image_points;

  std::unique_ptr<Cloud> _ref_cloud_ptr;
  std::unique_ptr<Cloud> _curr_cloud_ptr;

  PDPProjector *_projector = nullptr;

  Eigen::Isometry3f _motion = Eigen::Isometry3f::Identity();
  Eigen::Isometry3f _world_to_camera_pose = Eigen::Isometry3f::Identity();
};

}  // namespace srrg_projective_icp
