#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>
#include <srrg_system_utils/system_utils.h>
#include "srrg_projective_icp/pdp_utils.h"
#include <string>
namespace srrg_projective_icp {
  

  void assembleFloat5Image(Float3Image& image3_dst,
			   const Float5Image& error_image,
			   const float intensity_offset=0.,
			   const float intensity_scale=1.,
			   const float depth_offset=0.,
			   const float depth_scale=1.,
			   const float normals_offset=0.5,
			   const float normals_scale=0.5);

    void stack3Images(Float3Image& dest,
		    const Float3Image& src1,
		    const Float3Image& src2,
		    const Float3Image& src3);
}
