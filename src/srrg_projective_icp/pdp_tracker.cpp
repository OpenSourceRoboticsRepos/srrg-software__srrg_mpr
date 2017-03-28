#include "srrg_projective_icp/pdp_tracker.h"
#include "srrg_projective_icp/pdp_aligner.h"
#include "srrg_projective_icp/pdp_projector.h"

namespace srrg_projective_icp {

using std::string;
using std::unique_ptr;
using srrg_nicp_tracker::Tracker;
using srrg_projective_icp::Config;

PDPTracker::PDPTracker(PDPAligner::Ptr aligner_ptr,
                       PDPProjector::Ptr projector_ptr)
    : srrg_nicp_tracker::Tracker(aligner_ptr.get(), projector_ptr.get()),
      _aligner_ptr(aligner_ptr),
      _projector_ptr(projector_ptr) {}

PDPTracker::UniquePtr PDPTracker::makeTracker(Config::Camera config) {
  PDPProjector::Ptr projector_ptr = PDPProjector::makeProjector(config);
  auto aligner_ptr = PDPAligner::Ptr(new PDPAligner(projector_ptr));
  return PDPTracker::UniquePtr(new PDPTracker(aligner_ptr, projector_ptr));
}

PDPTracker::UniquePtr PDPTracker::makeTracker(const string& str_config) {
  return PDPTracker::makeTracker(Config::FromString(str_config));
}

}  // namespace srrg_projective_icp
