#include "srrg_projective_icp/normal_computer.h"
using srrg_core::Float3Image;

namespace srrg_projective_icp {

void NormalComputer::computeSimpleNormals() {
  _normal_image_border = Float3Image::zeros(_points_image_border.size());
  _normal_image_border = cv::Vec3f(0, 0, 0);
  int r_minus = 0;
  int r_plus = 0;
  int c_minus = 0;
  int c_plus = 0;
  for (int r = _row_gap; r < _points_image_border.rows - _row_gap; r++) {
    for (int c = _col_gap; c < _points_image_border.cols - _col_gap; c++) {
      r_minus = r - _row_gap;
      c_minus = c - _col_gap;
      r_plus = r + _row_gap;
      c_plus = c + _col_gap;
      const cv::Vec3f& p = _points_image_border.at<cv::Vec3f>(r_minus, c_minus);
      if (norm(p) == 0) { continue; }
      const cv::Vec3f& px = _points_image_border.at<cv::Vec3f>(r_minus, c_plus);
      if (norm(px) == 0) { continue; }
      const cv::Vec3f& py = _points_image_border.at<cv::Vec3f>(r_plus, c_minus);
      if (norm(py) == 0) { continue; }
      cv::Vec3f dx = px - p;
      cv::Vec3f dy = py - p;
      if (norm(dx) > _max_distance || norm(dy) > _max_distance) { continue; }

      cv::Vec3f n = dy.cross(dx);
      n = normalize(n);
      if (n.dot(p) > 0) { n = -n; }
      _normal_image_border.at<cv::Vec3f>(r, c) = n;
      if (r == 0 && c == 0) { std::cerr << n << std::endl; }
    }
  }
}

// from srrg_nicp
void NormalComputer::blurNormals(int window, int start) {
  _normal_image_smooth = Float3Image::zeros(_normal_image_border.size());
  int rows = _normal_image_smooth.rows;
  int cols = _normal_image_smooth.cols;
  for (int r = start + window; r < rows - start - window; r++) {
    for (int c = start + window; c < cols - start - window; c++) {
      cv::Vec3f n(0, 0, 0);
      for (int rr = -window; rr <= window; rr++) {
        for (int cc = -window; cc <= window; cc++) {
          n += _normal_image_border.at<cv::Vec3f>(r + rr, c + cc);
        }
      }
      float norm_val = norm(n);
      if (norm_val > 0) { n = normalize(n); }
      _normal_image_smooth.at<cv::Vec3f>(r, c) = n;
    }
  }
}

void NormalComputer::initMirroredPointImage(const Float3Image& points_image) {
  _points_image_border.create(points_image.rows + 2 * _row_gap,
                              points_image.cols + 2 * _col_gap);
  copyMakeBorder(points_image, _points_image_border, _row_gap, _row_gap,
                 _col_gap, _col_gap, CV_HAL_BORDER_REFLECT);
}
}  // namespace srrg_projective_icp
