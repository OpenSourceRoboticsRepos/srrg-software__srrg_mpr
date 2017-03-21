#pragma once

#include <srrg_nicp_tracker/tracker.h>

#include "srrg_projective_icp/pdp_aligner.h"

namespace srrg_projective_icp {

class PDPTracker : public srrg_nicp_tracker::Tracker {
  using Cloud = srrg_core_map::Cloud;
  using NamePairsT = std::vector<std::pair<std::string, std::string>>;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  static std::unique_ptr<srrg_nicp_tracker::Tracker> makeTracker();

  PDPTracker(PDPAligner::Ptr aligner_ptr, PDPProjector::Ptr projector_ptr);

private:
  // I would love to avoid storing it here, but the tracker from nicp does not
  // hold on to a pointer properly and I don't like memory leaks
  PDPAligner::Ptr _aligner_ptr = nullptr;
  PDPProjector::Ptr _projector_ptr = nullptr;
};

}  // namespace srrg_projective_icp
