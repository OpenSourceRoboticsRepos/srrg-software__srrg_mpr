#pragma once

namespace srrg_mpr{

  //! @brief Filtering Policies used in the generation of pyramids
  enum FilterPolicy { Ignore, Suppress, Clamp };

  //! @brief Type of Camera in use
  enum CameraType  { Pinhole, Spherical };

  //! @brief enumerates the different kind of channels
  enum ChannelType { Depth = 0x1, Intensity = 0x2, Normals = 0x3 };

  //! @brief possible modalities to act on a channel
  enum ChannelMode { Plain = 0x1, RowDerivative = 0x2, ColumnDerivative = 0x3 };

  //! @brief point status flag used in solver
  enum PointStatusFlag {
    Good = 0x0,
    Outside = 0x1,
    DepthOutOfRange = 0x2,
    Masked = 0x3,
    Occluded = 0x4,
    DepthError = 0x5,
    Invalid = 0x7
  };
  
}
