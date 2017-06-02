#pragma once

#include <srrg_system_utils/system_utils.h>
#include <srrg_types/types.hpp>

namespace srrg_projective_icp {
  /**
   * @brief      Class for computing normals. It extends the point image by
   *             reflecting its border and computes normals. It then blurs them
   *             and gives back only the relevant part of an image.
   */
  class NormalComputer {
  public:
    
    void setup(int col_gap,
	       int row_gap,
	       int blur_window,
	       float max_distance);
    void init(const srrg_core::Float3Image& points_image);

    void compute();

    inline const srrg_core::Float3Image& normalImage() const {
      return _normal_image;
    }

  protected:
	      // from srrg_nicp
	      void computeSimpleNormals();
	      void blurNormals(int window, int start);
	      srrg_core::Float3Image _points_image_border;
	      srrg_core::Float3Image _normal_image_border;
	      srrg_core::Float3Image _normal_image_smooth;
	      srrg_core::Float3Image _normal_image;
	      int _col_gap = 0;
	      int _row_gap = 0;
	      int _blur_window = 0;
	      int _rows = 0;
	      int _cols = 0;
	      float _max_distance = 0.0f;
  };

}  // namespace srrg_projective_icp
