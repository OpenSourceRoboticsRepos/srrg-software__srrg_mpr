#pragma once

#include <srrg_nicp_tracker/tracker.h>

namespace srrg_projective_icp {

class PDPTracker : public srrg_nicp_tracker::Tracker {
  using Cloud = srrg_core_map::Cloud;
  using NamePairsT = std::vector<std::pair<std::string, std::string>>;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  static std::unique_ptr<srrg_nicp_tracker::Tracker> makeTracker();

  PDPTracker();
};

}  // namespace srrg_projective_icp
