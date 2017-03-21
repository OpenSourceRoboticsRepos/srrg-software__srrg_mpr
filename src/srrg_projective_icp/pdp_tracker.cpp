#include "pdp_tracker.h"



namespace srrg_projective_icp {

using std::unique_ptr;
using srrg_nicp_tracker::Tracker;

PDPTracker::PDPTracker() {}

unique_ptr<Tracker> PDPTracker::makeTracker() {
  auto tracker_ptr = unique_ptr<Tracker>(new PDPTracker);
  return std::move(tracker_ptr);
}

}  // namespace srrg_projective_icp

