#pragma once

#include <Eigen/Core>

template <typename T>
class ImagePoint {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  ImagePoint(T row, T col) : _storage{col, row} {}
  T col() const { return _storage[0]; }
  T x() const { return _storage[0]; }
  T row() const { return _storage[1]; }
  T y() const { return _storage[1]; }

  static ImagePoint Project(const Eigen::Matrix3f& camera_matrix,
                            const Eigen::Vector3f& point) {
    const float iz = 1.0f / point.z();
    const Eigen::Vector3f camera_point = camera_matrix * point;
    return ImagePoint(camera_point[1] * iz,   // row
                      camera_point[0] * iz);  // col
  }

 private:
  Eigen::Matrix<T, 1, 2> _storage = Eigen::Matrix<T, 1, 2>::Zero();
};

using ImagePoint2i = ImagePoint<int>;
using ImagePoint2f = ImagePoint<float>;
