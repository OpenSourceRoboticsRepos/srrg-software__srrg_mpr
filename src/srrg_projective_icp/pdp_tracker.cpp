#include "srrg_projective_icp/pdp_tracker.h"
#include "srrg_projective_icp/pdp_aligner.h"
#include "srrg_projective_icp/pdp_projector.h"

namespace srrg_projective_icp {

using std::unique_ptr;
using srrg_nicp_tracker::Tracker;

PDPTracker::PDPTracker(PDPAligner::Ptr aligner_ptr,
                       PDPProjector::Ptr projector_ptr)
    : srrg_nicp_tracker::Tracker(aligner_ptr.get(), projector_ptr.get()),
      _aligner_ptr(aligner_ptr),
      _projector_ptr(projector_ptr) {}

unique_ptr<Tracker> PDPTracker::makeTracker() {
  auto projector_ptr = PDPProjector::makeProjector();
  auto aligner_ptr = PDPAligner::Ptr(new PDPAligner(projector_ptr));
  auto tracker_ptr =
      unique_ptr<Tracker>(new PDPTracker(aligner_ptr, projector_ptr));

  return std::move(tracker_ptr);
}

}  // namespace srrg_projective_icp
