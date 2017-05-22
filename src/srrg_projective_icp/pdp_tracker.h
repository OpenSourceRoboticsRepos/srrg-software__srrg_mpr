#pragma once

#include <srrg_nicp_tracker/tracker.h>

#include <map>
#include <string>

#include "srrg_projective_icp/config.h"
#include "srrg_projective_icp/pdp_aligner.h"

//#define __OVERRIDE_TRACKER__

namespace srrg_projective_icp {

class PDPTracker : public srrg_nicp_tracker::Tracker {
  using UniquePtr = std::unique_ptr<srrg_nicp_tracker::Tracker>;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  static UniquePtr makeTracker(srrg_projective_icp::Config::Camera config);
  static UniquePtr makeTracker(const std::string& config);
  static UniquePtr fromConfigFile(const std::string& config_file);

  PDPTracker(PDPAligner::Ptr aligner_ptr, PDPProjector::Ptr projector_ptr);
  //bdc, needed for relocalization test
  PDPProjector::Ptr projectorPtr(){return _projector_ptr;}

  #ifdef __OVERRIDE_TRACKER__
  //! processes a frame, froma raw depth image, updates the transform and adds the new colud to the local map
  //! @param depth : uint16_t depth image
  //! @param K: camera matrix
  //! @param depthSCale: the depth conversion to pass from pixel units to meters (for kinect 1e-3)
  //! @param seq: the seq field in the header of the ros Image message
  //! @param sensorOffset: the position of the camera on the base. 
  //! The pose offset is computed by the system in the reference frame of the base. This allows to handle multiple cams
  //! @param topic: the topic of the image
  virtual void processFrame(const srrg_core::RawDepthImage& depth, 
			    const srrg_core::RGBImage& rgb, 
			    const Eigen::Matrix3f& K, 
			    float depthScale, 
			    int seq,
			    double timestamp,
			    const std::string& topic = "/camera/depth/image_raw",
			    const std::string& frame_id = "/camera/depth/frame_id",
			    const Eigen::Isometry3f& sensor_offset = Eigen::Isometry3f::Identity(),
			    const Eigen::Isometry3f& odom_guess = Eigen::Isometry3f::Identity(),
			    const srrg_core::Matrix6f& odom_info = srrg_core::Matrix6f::Zero()) override;

  #endif
 private:
  // I would love to avoid storing it here, but the tracker from nicp does not
  // hold on to a pointer properly and I don't like memory leaks
  PDPAligner::Ptr _aligner_ptr = nullptr;
  PDPProjector::Ptr _projector_ptr = nullptr;
};

}  // namespace srrg_projective_icp
