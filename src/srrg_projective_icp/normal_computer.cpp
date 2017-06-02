#include "srrg_projective_icp/normal_computer.h"
using srrg_core::Float3Image;

namespace srrg_projective_icp {

void NormalComputer::compute() {
  // double start_time = srrg_core::getTime();
  computeSimpleNormals();
  // double end_time = srrg_core::getTime();
  // printf("sn time: %lf\n", end_time - start_time);

  // start_time = end_time;
  blurNormals(_blur_window, _blur_window);
  // end_time = srrg_core::getTime();
  // printf("tb time: %lf\n", end_time - start_time);

  // start_time = end_time;
  _normal_image = srrg_core::Float3Image::zeros(_rows, _cols);
  // copy only the relevant part without borders into a new image
  _normal_image_smooth(cv::Rect(_col_gap, _row_gap, _cols, _rows))
      .copyTo(_normal_image);
  // end_time = srrg_core::getTime();
  // printf("tb time: %lf\n", end_time - start_time);
}

void NormalComputer::computeSimpleNormals() {
  _normal_image_border = Float3Image::zeros(_points_image_border.size());
  _normal_image_border = cv::Vec3f(0, 0, 0);
  for (int r = _row_gap; r < _points_image_border.rows - _row_gap; r++) {
    const cv::Vec3f* up_row_ptr =
        _points_image_border.ptr<const cv::Vec3f>(r - _row_gap);
    const cv::Vec3f* row_ptr = _points_image_border.ptr<const cv::Vec3f>(r);
    const cv::Vec3f* down_row_ptr =
        _points_image_border.ptr<const cv::Vec3f>(r + _row_gap);
    cv::Vec3f* dest_row_ptr = _normal_image_border.ptr<cv::Vec3f>(r);
    for (int c = _col_gap; c < _points_image_border.cols - _col_gap;
         ++c, ++up_row_ptr, ++row_ptr, ++down_row_ptr, ++dest_row_ptr) {
      const cv::Vec3f& p = _points_image_border.at<cv::Vec3f>(r, c);
      // if z is null, skip;
      if (p[2] == 0) continue;

      const cv::Vec3f& px00 = row_ptr[c - _col_gap];
      if (px00[2] == 0) continue;

      const cv::Vec3f& px01 = row_ptr[c + _col_gap];
      if (px01[2] == 0) continue;

      const cv::Vec3f& py00 = up_row_ptr[c];
      if (py00[2] == 0) continue;

      const cv::Vec3f& py01 = down_row_ptr[c];
      if (py00[2] == 0) continue;

      cv::Vec3f dx = px01 - px00;
      cv::Vec3f dy = py01 - py00;
      if (norm(dx) > _max_distance || norm(dy) > _max_distance) { continue; }

      cv::Vec3f n = dy.cross(dx);
      n = normalize(n);
      if (n.dot(p) > 0) { n = -n; }
      dest_row_ptr[c] = n;
    }
  }
}

// from srrg_nicp
void NormalComputer::blurNormals(int window, int start) {
  _normal_image_smooth = Float3Image::zeros(_normal_image_border.size());
  int rows = _normal_image_smooth.rows;
  int cols = _normal_image_smooth.cols;
  Float3Image normal_integral;
  cv::integral(_normal_image_border, normal_integral, CV_32F);

  for (int r = start + window; r < rows - start - window; r++) {
    for (int c = start + window; c < cols - start - window; c++) {
      cv::Vec3f m11 = normal_integral.at<cv::Vec3f>(r + window, c + window);
      cv::Vec3f m00 = normal_integral.at<cv::Vec3f>(r - window, c - window);
      cv::Vec3f m01 = normal_integral.at<cv::Vec3f>(r - window, c + window);
      cv::Vec3f m10 = normal_integral.at<cv::Vec3f>(r + window, c - window);
      cv::Vec3f n_sum = m11 + m00 - m01 - m10;
      if (n_sum.dot(n_sum) > _max_distance)
        _normal_image_smooth.at<cv::Vec3f>(r, c) = normalize(n_sum);
      else
        _normal_image_smooth.at<cv::Vec3f>(r, c) = cv::Vec3f(0, 0, 0);
    }
  }
}

NormalComputer::NormalComputer(int col_gap,
                                    int row_gap,
                                    int blur_window,
                                    float max_distance) {
  _col_gap = col_gap;
  _row_gap = row_gap;
  _blur_window = blur_window;
  _max_distance = max_distance;
}

void NormalComputer::initPointImage(const Float3Image& points_image) {
  _rows = points_image.rows;
  _cols = points_image.cols;
  _points_image_border.create(points_image.rows + 2 * _row_gap,
                              points_image.cols + 2 * _col_gap);
  copyMakeBorder(points_image, _points_image_border, _row_gap, _row_gap,
                 _col_gap, _col_gap, cv::BORDER_REFLECT);
}
}  // namespace srrg_projective_icp
