#pragma once

#include <srrg_types/types.hpp>

namespace srrg_projective_icp {
/**
 * @brief      Class for computing normals. It extends the point image by
 *             reflecting its border and computes normals. It then blurs them
 *             and gives back only the relevant part of an image.
 */
class NormalComputer {
 public:
  NormalComputer(const srrg_core::Float3Image& points_image,
                 int col_gap,
                 int row_gap,
                 int blur_window,
                 float max_distance)
      : _col_gap{col_gap},
        _row_gap{row_gap},
        _blur_window{blur_window},
        _rows{points_image.rows},
        _cols{points_image.cols},
        _max_distance{max_distance} {
    initMirroredPointImage(points_image);
  }

  inline const srrg_core::Float3Image& computeNormals() {
    computeSimpleNormals();
    blurNormals(_blur_window, 0);
    _normal_image = srrg_core::Float3Image::zeros(_rows, _cols);
    // copy only the relevant part without borders into a new image
    _normal_image_smooth(cv::Rect(_col_gap, _row_gap, _cols, _rows))
        .copyTo(_normal_image);
    return _normal_image;
  }

  inline const srrg_core::Float3Image& normal_image() const {
    return _normal_image;
  }

 protected:
  // from srrg_nicp
  void computeSimpleNormals();
  void blurNormals(int window, int start);
  void initMirroredPointImage(const srrg_core::Float3Image& points_image);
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
