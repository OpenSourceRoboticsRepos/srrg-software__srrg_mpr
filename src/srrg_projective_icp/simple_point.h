#pragma once

#include <Eigen/Core>

class SimplePoint {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  SimplePoint(const Eigen::Vector3f& point,
              const Eigen::Vector3f& normal,
              float intensity)
      : _point{point}, _normal{normal}, _intensity{intensity} {}
  const Eigen::Vector3f& point() const { return _point; }
  const Eigen::Vector3f& normal() const { return _normal; }
  float intensity() const { return _intensity; }

 private:
  Eigen::Vector3f _point = Eigen::Vector3f::Zero();
  Eigen::Vector3f _normal = Eigen::Vector3f::Zero();
  float _intensity = 0.0f;
};
