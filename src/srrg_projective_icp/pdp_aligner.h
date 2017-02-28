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

    _rows = _projector->imageRows();
    _cols = _projector->imageCols();
    _cam = Camera(_rows, _cols, _projector->K());

    _ref_gray_image = ref_gray_image;
    _moving_gray_image = curr_gray_image;

    _projector->unproject(*_ref_cloud_ptr, ref_depth_image, ref_color_image);
    _reference_depth_image_normals = _projector->normals();

    _projector->unproject(*_curr_cloud_ptr, curr_depth_image, curr_color_image);
    _world_points =
        CombinePointsWithGray(_projector->points(), curr_gray_image);
    _world_points_normals = FromCvImage(_projector->normals());

    srrg_nicp::convert_16UC1_to_32FC1(_reference_depth_image, ref_depth_image);

    _cam.updateImageDirections();
    // the bottom line projects all points of the image in the current frame
    _cam.projectPoints(_reference_image_points, _world_points, true);
    _solver.setKernelThreshold(10000);

    ref_gray_image.convertTo(_reference_color_image, CV_32F);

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
    // t_start_solve=getTime();
    _solver.init(_cam, _world_points, _world_points_normals,
                 _reference_image_points, _reference_depth_image,
                 _reference_color_image, _reference_depth_image_normals);

    Timer timer;
    _solver.oneRound(false);
    fprintf(stderr, "solver took %lu ms\n", timer.measure(Timer::Units::Milli));
    _cam = _solver.camera();
    // t_end_solve=getTime();
    updateCamera();
  }

  void updateCamera() {
    _camera_matrix = _projector->K();
    _cam = Camera(_rows, _cols, _camera_matrix, _cam.worldToCameraPose());
    _cam.setWorldToCameraPose(_motion * _cam.worldToCameraPose());

    Eigen::Isometry3f &reference_transform = _clouds[_ref_cloud_ptr.get()];
    reference_transform = _cam.worldToCameraPose().inverse();
    updateGL();

    RGBImage shown_image(_rows, _cols);
    shown_image = cv::Vec3b(255, 255, 255);

    Vector4fVector current_image_points;
    const bool keep_indices = true;
    // double t_start_projection=getTime();
    _cam.projectPoints(current_image_points, _world_points, keep_indices);
    // double t_end_projection=getTime();

    drawPoints(shown_image, _reference_image_points, 1);
    drawPoints(shown_image, current_image_points, 1);
    cv::imshow("pdp_solver_test", shown_image);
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
  Eigen::Isometry3f _motion;
  float _dt;
  float _dr;
  Camera _cam;
  PDPSolver _solver;
  cv::Mat _depth_image_int, _moving_image_int;
  cv::Mat _ref_gray_image, _moving_gray_image;
  Vector4fVector _world_points;
  Vector3fVector _world_points_normals;
  FloatImage _reference_depth_image, _reference_color_image;
  Float3Image _reference_depth_image_normals;
  Vector4fVector _reference_image_points;

  std::unique_ptr<Cloud> _ref_cloud_ptr;
  std::unique_ptr<Cloud> _curr_cloud_ptr;

  PDPProjector *_projector = nullptr;
};

}  // namespace srrg_projective_icp
