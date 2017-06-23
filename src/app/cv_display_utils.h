#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>
#include <srrg_system_utils/system_utils.h>
#include "srrg_projective_icp/minimal_solver.h"
#include <string>
namespace srrg_projective_icp {

  void assembleErrorImage(Float3Image& image3_dst, const Float5Image& error_image);
  
  void assemblePyramidImages(Float3Image& image3_dst,
			     const Float5Image& image,
			     const Float5Image& sobel_row_image,
			     const Float5Image& sobel_col_image,
			     const std::string& image_name = "INPUT");
}
