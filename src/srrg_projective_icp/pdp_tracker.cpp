#include "pdp_tracker.h"
#include "srrg_system_utils/system_utils.h"


namespace srrg_projective_icp {
  using srrg_core::getTime;
  using namespace std;
  
  void PDPTracker::setImages(const srrg_core::RawDepthImage& raw_depth,
			      const srrg_core::RGBImage& raw_rgb) {
    PDPAligner::setFixedImages(raw_depth, raw_rgb);
  }


  void PDPTracker::compute() {
    using namespace std;
    setup();
    // compute the pyramid of the moving image
    double time_pyramid=getTime();

    // compute the pyramid of the fixed_image
    buildPyramid(_depth_fixed_raw, _rgb_fixed_raw);
    _pyramid_generator.compute();
    time_pyramid=getTime()-time_pyramid;
    _stats.time_pyramid = time_pyramid;

    if (! _moving_pyramid.empty()) {
      align(_pyramid_generator.pyramid(), _moving_pyramid);
      _global_T=_global_T*_T.inverse();
      _stats.global_T=_global_T;
    }
    _moving_pyramid=_pyramid_generator.pyramid();
  }
  
}
