#pragma once

#include <srrg_nicp_tracker/tracker.h>

#include <map>
#include <string>

#include "srrg_projective_icp/config.h"
#include "srrg_projective_icp/pdp_aligner.h"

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
  
 private:
  // I would love to avoid storing it here, but the tracker from nicp does not
  // hold on to a pointer properly and I don't like memory leaks
  PDPAligner::Ptr _aligner_ptr = nullptr;
  PDPProjector::Ptr _projector_ptr = nullptr;
};

}  // namespace srrg_projective_icp
