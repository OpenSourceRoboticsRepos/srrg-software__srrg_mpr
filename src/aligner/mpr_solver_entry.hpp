#pragma once

//srrg_core
#include <srrg_types/vector_2d.h>
#include <srrg_types/defs.h>

namespace srrg_mpr {

  // SolverEntry: an entry of the Solver is represented in this way
  struct SolverEntry {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    SolverEntry(const int index       = -1,
                const float intensity = 0.f,
                const float depth     = std::numeric_limits<float>::max(),
                const Eigen::Vector3f& point        = Eigen::Vector3f::Zero(),
                const Eigen::Vector3f& normal       = Eigen::Vector3f::Zero(),
                const Eigen::Vector3f& camera_point = Eigen::Vector3f::Zero(),
                const Eigen::Vector2f& image_point  = Eigen::Vector2f::Zero()) {
      _index = index;
      _depth = depth;
      _intensity = intensity;
      _point = point;
      _normal = normal;
      _camera_point = camera_point;
      _image_point = image_point;
    }

    // get the prediction for the solver as a Vector5f
    inline Vector5f prediction() const {
      Vector5f pred;
      pred << _intensity, _depth, _normal[0], _normal[1], _normal[2];
      return pred;
    }

    int   _index;                   // index of projected point
    float _intensity;               // intensity
    float _depth;                   // depth
    Eigen::Vector3f _point;         // point after applying transform
    Eigen::Vector3f _normal;        // normal after applying transform
    Eigen::Vector3f _camera_point;  // camera point in camera coords if pinhole,
    // in polar if spherical
    Eigen::Vector2f _image_point;   // point in image coords
  };

  typedef srrg_core::Vector2D<SolverEntry,
                              Eigen::aligned_allocator<SolverEntry> > SolverEntries;
}
