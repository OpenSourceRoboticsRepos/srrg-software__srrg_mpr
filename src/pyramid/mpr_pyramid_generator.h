#pragma once
// srrg_core
#include <srrg_types/cloud_3d.h>
#include <srrg_image_utils/depth_utils.h>
#include <srrg_image_utils/point_image_utils.h>
// srrg_mpr
#include <utils/mpr_utils.h>
#include <types/parameters.h>
#include "mpr_pyramid.h"

#include <iostream>
#include <vector>

namespace srrg_mpr {

  // MPRPyramidGenerator: generate the pyramidLevels
  class MPRPyramidGenerator {
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    MPRPyramidGenerator(PyramidGeneratorParameters* parameters_);
    ~MPRPyramidGenerator() {}

    // sets the images. Remember to call compute() afterwards
    void setImages(const srrg_core::RawDepthImage& raw_depth,
                   const srrg_core::RGBImage& raw_rgb);

    // get the pyramid vector calculated after compute()
    inline MPRPyramid& pyramid() { return _pyramid; }

    // get the set of parameters used in this pyramid generator
    const PyramidGeneratorParameters& constParameters() const {return *_parameters;}
    
    // calculates the pyramid (stored in _pyramid)
    void compute();

  private:
    // prepares the storage
    void prepareContainers();

    // asserts if the images are compatible with config
    void checkImageSizes(const srrg_core::RawDepthImage& depth_image,
                         const srrg_core::RGBImage& rgb_image);

    // computes the derivatives and applies the filtering
    void computeDerivatives(MPRPyramidLevel& level);

    void makeCloud(MPRPyramidLevel& level, const Float3Image& direction_vectors);

    PyramidGeneratorParameters* _parameters;
    
    bool _containers_ready;
    MPRPyramid _pyramid;

    srrg_core::RawDepthImage _raw_depth;          // depth image (uint16)
    srrg_core::UnsignedCharImage _raw_intensity;  // intensity (0-255) (uint8)
    srrg_core::FloatImage _depth;                 // depth image (mm)
    srrg_core::FloatImage _intensity;             // grayscale image
    srrg_core::UnsignedCharImage _mask;           // invalid pixels in source
    Float3Image _normals;                         // normals of input image
    Float3Image _points;                          // 2D points of input image

    Float3Image _direction_vectors;  // image of the direction vectors of pixel
    // (to compute cloud)
    Float3Image _cross_normals;      // normals after cross product

    MPRPyramidLevel _top_pyramid;

    // WorkspaceEntry: contains some per level temporaries to avoid newer(s)
    struct WorkspaceEntry {
      void resize(const int rows, const int cols);
      int _rows = 0;
      int _cols = 0;
      Float3Image _direction_vectors;
      FloatImage  _intensity;
      FloatImage  _depth;
      Float3Image _scaled_normals;
      Float3Image _normals;
    };

    std::vector<WorkspaceEntry> _workspace;
  };
}
