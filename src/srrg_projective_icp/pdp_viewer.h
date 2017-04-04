#pragma once
#include <srrg_core_map_viewers/cloud_viewer.h>
#include <srrg_nicp/depth_utils.h>
#include <srrg_nicp/pinhole_projector.h>

#include "srrg_projective_icp/pdp_aligner.h"
#include "srrg_projective_icp/pdp_defs.h"
#include "srrg_projective_icp/pdp_projector.h"
#include "srrg_projective_icp/points_utils.h"
#include "srrg_projective_icp/timer.h"

namespace srrg_projective_icp {

class ShowCloudTrigger;

class PDPViewer : public srrg_core_map_gui::CloudViewer {
  using Cloud = srrg_core_map::Cloud;
  using Timer = time_utils::Timer;

  friend ShowCloudTrigger;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  PDPViewer(PDPProjector::Ptr projector_ptr,
            const RawDepthImage& moved_depth,
            const RawDepthImage& static_depth,
            const RGBImage& moved_color,
            const RGBImage& static_color,
            bool show_images = false)
      : _aligner(projector_ptr, show_images) {
    _motion.setIdentity();
    _dt = 0.005;
    _dr = 0.005;
    _moved_cloud_ptr.reset(new Cloud);
    _static_cloud_ptr.reset(new Cloud);
    _projector = projector_ptr;
    // fill reference depth image and normals
    _projector->unproject(*_moved_cloud_ptr, moved_depth, moved_color);
    _projector->unproject(*_static_cloud_ptr, static_depth, static_color);
    this->addCloud(_moved_cloud_ptr.get());
    this->addCloud(_static_cloud_ptr.get());
    _aligner.setMovingImages(moved_depth, moved_color);
    _aligner.setStaticImages(static_depth, static_color);
    fprintf(stderr, "Created viewer\n");
  }

  void align() {
    _motion.setIdentity();
    Timer timer;
    Eigen::Isometry3f dt = _clouds[_static_cloud_ptr.get()].inverse() *
                           _clouds[_moved_cloud_ptr.get()];
    _aligner.align(dt);
    fprintf(stderr, "aligner took %lu ms\n",
            timer.measure(Timer::Units::Milli));
    std::cerr << "T: \n" << _aligner.T().matrix() << std::endl;
    _clouds[_moved_cloud_ptr.get()] =
        _clouds[_static_cloud_ptr.get()] * _aligner.T();
    updateGL();
  }
  void updateCamera() {
    _clouds[_moved_cloud_ptr.get()] = _motion * _clouds[_moved_cloud_ptr.get()];
    updateGL();
  }
  // intercept key
  void keyPressEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_X) {
      align();
      return;
    }
    if (e->key() == Qt::Key_A) {
      std::cerr << "Static: \n"
                << _clouds[_static_cloud_ptr.get()].matrix() << std::endl;
      std::cerr << "Moving: \n"
                << _clouds[_moved_cloud_ptr.get()].matrix() << std::endl;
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
    CloudViewer::keyPressEvent(e);
  }

  inline PDPAligner& aligner() { return _aligner; }

  float _dt;
  float _dr;
  PDPAligner _aligner;

  std::unique_ptr<Cloud> _moved_cloud_ptr;
  std::unique_ptr<Cloud> _static_cloud_ptr;
  PDPProjector::Ptr _projector = nullptr;
  Eigen::Matrix3f _camera_matrix;
  Eigen::Isometry3f _motion = Eigen::Isometry3f::Identity();
};

class ShowCloudTrigger : public srrg_nicp::BaseAligner::Trigger {
 public:
  ShowCloudTrigger(PDPViewer* viewer,
                   srrg_nicp::BaseAligner* aligner,
                   int event,
                   int priorty)
      : srrg_nicp::BaseAligner::Trigger(aligner, event, priorty),
        _viewer{viewer} {}
  ~ShowCloudTrigger() override {}

  void action(srrg_nicp::BaseAligner::TriggerEvent event,
              void* parameters = 0) override {
    if (_viewer) {
      _viewer->_clouds[_viewer->_moved_cloud_ptr.get()] =
          _viewer->_clouds[_viewer->_static_cloud_ptr.get()] * _aligner->T();
      _viewer->updateGL();
    }
  }

 private:
  PDPViewer* _viewer = nullptr;
};

}  // namespace srrg_projective_icp
