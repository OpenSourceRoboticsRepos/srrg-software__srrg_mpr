#include <srrg_image_utils/point_image_utils.h>
#include <srrg_image_utils/depth_utils.h>
#include "pdp_utils.h"
#include "pdp_pyramid_generator.h"

// uncomment to enable the non-opencv scaling
#define _USE_CV_SCALING_

namespace srrg_projective_icp {
  using namespace std;

  void PDPPyramidGenerator::WorkspaceEntry::resize(int rows, int cols){
    this->rows=rows;
    this->cols=cols;
    direction_vectors.create(rows,cols);
    intensity.create(rows,cols);
    depth.create(rows,cols);
    scaled_normals.create(rows,cols);
    normals.create(rows,cols);
  }

  
  
  PDPPyramidGenerator::PDPPyramidGenerator() {
    _containers_ready = false;
  }

  void PDPPyramidGenerator::checkImageSizes(const srrg_core::RawDepthImage& depth_image,
					   const srrg_core::RGBImage& rgb_image) {
    if (depth_image.size()!=cv::Size(_config.cols, _config.rows)) {
      cerr << depth_image.rows << "x" << depth_image.cols << endl;
      cerr << _config.rows << "x" << _config.cols << endl;
      throw std::runtime_error("depth image size mismatch");
    }
    if (_config.has_intensity && rgb_image.size()!=cv::Size(_config.cols, _config.rows)) {
      throw std::runtime_error("rgb image size mismatch");
    }
  }

  
  void PDPPyramidGenerator::setImages(const srrg_core::RawDepthImage& raw_depth,
				      const srrg_core::RGBImage& raw_rgb) {
    checkImageSizes(raw_depth, raw_rgb);
    _raw_depth = raw_depth;
    _mask = ((_raw_depth==0));

    // grow the mask
    srrg_core::growMaskImage(_mask,
			     _mask,
			     _config.normals_blur_region_size);

    // convert to mm
    _depth = _raw_depth * 1e-3f;
    // Convert rgb image to grayscale. First convert uint8_t to 1 channel,
    // then convert the 1 channel image to float type.
    if(_config.has_intensity) {
      cv::cvtColor(raw_rgb, _raw_intensity, CV_RGB2GRAY);
      _intensity = _raw_intensity * (1. / 255);
    }
  }

  void PDPPyramidGenerator::prepareContainers() {
    if (_containers_ready) { return; }
    cerr << __PRETTY_FUNCTION__ << endl;
    if(_config.rows == 0 || _config.cols == 0)
      throw std::runtime_error("Cannot prepare containers.");
    if (_config.camera_type == PDPPyramidLevel::CameraType::Pinhole && _config.camera_matrix == Eigen::Matrix3f::Identity()) {
      throw std::runtime_error("Cannot prepare containers.");
    }
    if (_config.camera_type == PDPPyramidLevel::CameraType::Spherical && _config.spherical_camera_matrix == Eigen::Vector4f::Zero()) {
      throw std::runtime_error("Cannot prepare containers.");
    }


    size_t num_levels=_config.scales.size();
    _pyramid.resize(num_levels);
    _workspace.resize(num_levels);
    for (size_t level_num=0; level_num<num_levels; ++level_num) {
      int scale=_config.scales[level_num];
      const float& camera_scaling = 1. / (float)scale;
      const float rows = camera_scaling * (float)_config.rows;
      const float cols = camera_scaling * (float)_config.cols;

      PDPPyramidLevel& pyr=_pyramid[level_num];
      pyr=PDPPyramidLevel(rows,cols);
      pyr.min_depth=_config.min_depth;
      pyr.max_depth=_config.max_depth;

      Eigen::Matrix3f& scaled_K = pyr.camera_matrix;
      //TODO: manage the scaling
      Eigen::Vector4f& spherical_scaled_K = _config.spherical_camera_matrix;
      scaled_K=_config.camera_matrix; 
      scaled_K.block<2, 3>(0, 0) *= camera_scaling;
      scaled_K.row(2) << 0, 0, 1;

      pyr.sensor_offset=constConfig().sensor_offset;
      pyr.camera_type = constConfig().camera_type;
      WorkspaceEntry& ws=_workspace[level_num];
      ws.resize(rows, cols);
      switch(constConfig().camera_type) {
      case PDPPyramidLevel::Pinhole:
	srrg_core::initializePinholeDirections(ws.direction_vectors, scaled_K);
	break;
      case PDPPyramidLevel::Spherical:
    srrg_core::initializeSphericalDirections(ws.direction_vectors, scaled_K);
	break;
      default:
	throw std::runtime_error("unknown camera model");
      }
    }

    // compute image directions
    _direction_vectors.create(_config.rows, _config.cols);
      switch(constConfig().camera_type) {
      case PDPPyramidLevel::Pinhole:
	srrg_core::initializePinholeDirections(_direction_vectors, _config.camera_matrix); 
	break;
      case PDPPyramidLevel::Spherical:
    srrg_core::initializeSphericalDirections(_direction_vectors, _config.camera_matrix);
	break;
      default:
	throw std::runtime_error("unknown camera model");
      }

    _top_pyramid.resize(_config.rows,_config.cols);
    _containers_ready = true;
  }

  void PDPPyramidGenerator::computeDerivatives(PDPPyramidLevel&  pyr) {
    using namespace srrg_core;

    // these are for the normalization
    const float i2 = pow(_config.intensity_derivative_threshold,2);
    const float d2 = pow(_config.depth_derivative_threshold,2);
    const float n2 = pow(_config.depth_derivative_threshold,2);
    
    const int rows=pyr.rows;
    const int cols=pyr.cols;

    // we start from 1st row
    for (int r=1; r<rows-1; ++r){

      // fetch the row vectors
      // in the iteration below we start from the 1st column
      // so we increment the pointers by 1 

      unsigned char* mask_ptr=pyr.mask.ptr<unsigned char>(r)+1;
      PDPPyramidImageEntry* entry_ptr_r0=pyr.image.rowPtr(r-1)+1;
      PDPPyramidImageEntry* entry_ptr=pyr.image.rowPtr(r)+1;
      PDPPyramidImageEntry* entry_ptr_r1=pyr.image.rowPtr(r+1)+1;

      for (int c=1; c<cols-1;
	   ++c,  ++mask_ptr, ++entry_ptr_r0, ++entry_ptr, ++entry_ptr_r1){

	Vector5f& point_r0=entry_ptr_r0->point;
	Vector5f& point_r1=entry_ptr_r1->point;
	Vector5f& point_c0=(entry_ptr-1)->point;
	Vector5f& point_c1=(entry_ptr+1)->point;
	Matrix5_2f& derivatives=entry_ptr->derivatives;
	
	derivatives.col(1) = .5*point_r1 - .5*point_r0;
	derivatives.col(0) = .5*point_c1 - .5*point_c0;

	// here we ignore, clamp or suppress
	// the derivatives according to the selected policy
	float inorm2=derivatives.row(0).squaredNorm();
	if (inorm2>i2) {
	  float nfactor=sqrt(i2/inorm2);
	  switch(_config.intensity_policy) {
	  case Suppress:
	    *mask_ptr=1;
	    continue;
	  case Clamp:
	    derivatives.row(0)*=nfactor;
	    break;
	  default:;
	  }
	}
	
	float dnorm2=derivatives.row(1).squaredNorm();
	if (dnorm2>d2) {
	  float nfactor=sqrt(d2/dnorm2);
	  switch(_config.depth_policy) {
	  case Suppress:
	    *mask_ptr=1;
	    continue;
	  case Clamp:
	    derivatives.row(1)*=nfactor;
	    break;
	  default:;
	  }
	}

	float nnorm2= derivatives.block<3,2>(2,0).squaredNorm();
	if (nnorm2>n2) {
	  float nfactor=sqrt(n2/nnorm2);
	  switch(_config.normals_policy) {
	  case Suppress:
	    *mask_ptr=1;
	    continue;
	  case Clamp:
	    derivatives.block<3,2>(2,0)*=nfactor;
	    break;
	  default:;
	  }
	}
      }
    }
  }

  void PDPPyramidGenerator::makeCloud(PDPPyramidLevel& pyr,
				      const Float3Image& direction_vectors){
    int rows=pyr.rows;
    int cols=pyr.cols;
    pyr.cloud.resize(rows*cols);
    int num_points=0;
    for (int r=0; r<rows; ++r){
      const unsigned char* mask_ptr= pyr.mask.empty() ? 0 : pyr.mask.ptr<const unsigned char>(r);
      const PDPPyramidImageEntry* entry_ptr = pyr.image.rowPtr(r);
      const cv::Vec3f* dir_ptr=direction_vectors.ptr<const cv::Vec3f>(r);
      for (int c=0; c<cols; ++c, ++entry_ptr, ++dir_ptr) {
	if (!mask_ptr || !*mask_ptr){
	  const PDPPyramidImageEntry& entry = *entry_ptr;
	  srrg_core::RichPoint3D& cloud_point = pyr.cloud[num_points];
	  Eigen::Map<const Eigen::Vector3f> dir(&((*dir_ptr)[0]));
	  const float& intensity=entry.point(0);
	  const float& depth=entry.point(1);
	  const Eigen::Vector3f& normal=entry.point.block<3,1>(2,0);
	  cloud_point=srrg_core::RichPoint3D(constConfig().sensor_offset * (dir * depth),
					     constConfig().sensor_offset.linear() * normal,
					     1.,
					     Eigen::Vector3f(intensity, intensity, intensity));
	  ++num_points;
	}
	
	if (mask_ptr){
	  ++mask_ptr;
	}
      }
    }
    if (num_points)
      pyr.cloud.resize(num_points);
    else
      pyr.cloud.clear();
  }

  
  void PDPPyramidGenerator::compute() {
    using namespace std;
    using namespace srrg_core;

    if (!_config.rows || !_config.cols) {
      throw std::runtime_error("brother, remember you are gonna die!");
    }
    double start_method = srrg_core::getTime();

    prepareContainers();

    // compute Points_Image, i.e. Float3Image containing for each pixel
    // a 3d vector with the 3d point coordinates
    computePointsImage(_points,
		       _direction_vectors,
		       _depth,
		       _config.min_depth,
		       _config.max_depth);
    
    computeSimpleNormals(_cross_normals, _points,
			 _config.normals_cross_region_range,
			 _config.normals_cross_region_range,
			 _config.normals_max_endpoint_distance);
    
    normalBlur(_normals, _cross_normals, _config.normals_blur_region_size);

    _top_pyramid.has_intensity = _config.has_intensity;
    _top_pyramid.initialize(_intensity, _depth, _normals);
    _top_pyramid.mask=_mask;
    
    // iterate over _level_parameter_vector
    // double start_time = srrg_core::getTime();
    size_t num_levels=_config.scales.size();
    for (size_t level_num=0; level_num<num_levels; ++level_num) {
      PDPPyramidLevel& pyr=_pyramid[level_num];
      pyr.has_intensity = _config.has_intensity;
      WorkspaceEntry& ws=_workspace[level_num];
      cv::Size level_size(pyr.cols, pyr.rows);
      Cloud3D& current_cloud=pyr.cloud;
      const int scale=_config.scales[level_num];
      if (scale != 1) {
#ifdef _USE_CV_SCALING_	
	cv::resize(_intensity,  ws.intensity, level_size);
	shrinkDepth(ws.depth, _depth, scale, true);
	//cv::resize(_depth, ws.depth, level_size);
	pyr.mask = (ws.depth == 0.f);
	// srrg_core::growMaskImage(pyr.mask,
	// 			 pyr.mask,
	// 			 _config.normals_blur_region_size);
	
	//	cv::resize(_mask, pyr.mask, level_size);
	cv::resize(_normals, ws.scaled_normals, level_size);
	normalBlur(ws.normals, ws.scaled_normals,
		   _config.normals_cross_region_range/scale+1);
#else// _USE_CV_SCALING_
	_top_pyramid.scale(pyr);
#endif// _USE_CV_SCALING_
	
      } else {
#ifdef _USE_CV_SCALING_	
	ws.depth     = _depth;
	ws.intensity = _intensity;
	ws.normals   = _normals;
	pyr.mask     = _mask;
#else// _USE_CV_SCALING_
	pyr=_top_pyramid;
#endif// _USE_CV_SCALING_
      }
#ifdef _USE_CV_SCALING_	
      pyr.initialize(ws.intensity, ws.depth, ws.normals);
#endif// _USE_CV_SCALING_
      computeDerivatives(pyr);

      makeCloud(pyr, ws.direction_vectors);
    }

    double end_method = srrg_core::getTime();
  }

}  // namespace srrg_projective_icp
