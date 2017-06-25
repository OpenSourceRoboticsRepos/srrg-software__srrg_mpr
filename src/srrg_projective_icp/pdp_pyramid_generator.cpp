#include <srrg_image_utils/point_image_utils.h>
#include <srrg_image_utils/depth_utils.h>
#include "pdp_utils.h"
#include "pdp_pyramid_generator.h"

// uncomment to visualize the derivatives(Sobel)
//#define __CHECK_DERIVATIVES__

namespace srrg_projective_icp {
  using namespace std;
  // TODO: for my girls (Bartola and Igorine)
  //
  // this whole stuff sucks enormously from alignment point of view
  // we fucking need to have the data aligned at 16 bytes
  // if we want to ever use SSE
  // 1. i would go for a complete refucktoring of
  //    Float5image, by using srrg_types Array2D, where an item of the array
  //    has all required fields (int, depth, normal, and derivatives)
  // 2. reimplement the resize on this
  // 3. reimplement a derivative (not SOBEL!!!!) on this structure /*done*/
  // ALL OF THE ABOVE AFTER THE PAPER
  //
  // .G
  
  
  
  PDPPyramidGenerator::PDPPyramidGenerator(const Eigen::Matrix3f& K) {
    _normal_cross_region_size=3;
    _normal_blur_region_size=3;
    _min_depth=0.3f;
    _max_depth=10.f;
    _normal_max_endpoint_distance=0.3;
    
    // filtering policies
    _intensity_derivative_threshold=10;
    _depth_derivative_threshold = 0.5;
    _normals_derivative_threshold= 0.1;
    _intensity_policy=Ignore;
    _depth_policy=Suppress;
    _normals_policy=Clamp;
    _rows=0;
    _cols=0;
    _containers_ready = false;
    setCameraMatrix(K);
  }

  void PDPPyramidGenerator::checkImageSizes(const srrg_core::RawDepthImage& depth_image,
					   const srrg_core::RGBImage& rgb_image) {
    if (depth_image.size()!=cv::Size(_cols, _rows)) {
      cerr << depth_image.rows << "x" << depth_image.cols << endl;
      cerr << _rows << "x" << _cols << endl;
      throw std::runtime_error("depth image size mismatch");
    }
    if (rgb_image.size()!=cv::Size(_cols, _rows)) {
      throw std::runtime_error("rgb image size mismatch");
    }
  }

  
  void PDPPyramidGenerator::setImages(const srrg_core::RawDepthImage& depth_image,
				    const srrg_core::RGBImage& rgb_image) {
    checkImageSizes(depth_image, rgb_image);
    // transform millimeters to meters
    _raw_depth_image=depth_image;
    _mask_image = ((depth_image==0));
    srrg_core::growMaskImage(_mask_image,
			     _mask_image,
			     _normal_blur_region_size);

    _depth_image = _raw_depth_image * 1e-3f;
    // Convert rgb image to grayscale. First convert uint8_t to 1 channel,
    // then convert the 1 channel image to float type.
    cv::Mat gray_image;
    cv::cvtColor(rgb_image, gray_image, CV_RGB2GRAY);
    _gray_image = gray_image * (1. / 255);
  }

  void PDPPyramidGenerator::addLevelParameter(const int s, const int it) {
    _level_parameter_vector.push_back(PDPLevelParameters(s, it));
    _containers_ready = false;
  }

  void PDPPyramidGenerator::prepareContainers() {
    if (_containers_ready) { return; }
    if (_camera_matrix == Eigen::Matrix3f::Identity() || _rows == 0 || _cols == 0) {
      throw std::runtime_error("Cannot prepare containers.");
    }

    size_t num_levels=_level_parameter_vector.size();
    _pyramid_levels.resize(num_levels);
    _direction_vectors_pyramid.resize(num_levels);
    for (size_t level_num=0; level_num<num_levels; ++level_num) {
      const PDPLevelParameters& param=_level_parameter_vector[level_num];
      PDPPyramidLevel& level=_pyramid_levels[level_num];
      Float3Image& direction_image=_direction_vectors_pyramid[level_num];

      const float& camera_scaling = 1. / (float)param.scale;
      const float rows = camera_scaling * (float)_rows;
      const float cols = camera_scaling * (float)_cols;
      
      level=PDPPyramidLevel(rows,cols);
      Eigen::Matrix3f& scaled_K = level.camera_matrix;
      scaled_K=_camera_matrix; 
      scaled_K.block<2, 3>(0, 0) *= camera_scaling;
      scaled_K.row(2) << 0, 0, 1;
      direction_image.create(rows, cols);
      srrg_core::initializePinholeDirections(direction_image, scaled_K); 
      
    }
    _containers_ready = true;
    // compute image directions
    _direction_vectors_image.create(_rows, _cols);
    srrg_core::initializePinholeDirections(_direction_vectors_image, _camera_matrix); 

  }

  void PDPPyramidGenerator::computeDerivatives(PDPPyramidLevel&  pyr) {
    using namespace srrg_core;
    const Float5Image& full_img=pyr.full;
    Float5Image& dr_img=pyr.full_derivative_r;
    Float5Image& dc_img=pyr.full_derivative_c;

    // these are for the normalization
    const float i2 = pow(_intensity_derivative_threshold,2);
    const float d2 = pow(_depth_derivative_threshold,2);
    const float n2 = pow(_depth_derivative_threshold,2);
    
    const int rows=pyr.rows;
    const int cols=pyr.cols;

    // we start from 1st row
    for (int r=1; r<rows; ++r){

      // fetch the row vectors
      // in the iteration below we start from the 1st column
      // so we increment the pointers by 1 

      unsigned char* mask_ptr=pyr.mask.ptr<unsigned char>(r)+1;
      const Vec5f* full_ptr_r0=full_img.ptr<const Vec5f>(r-1)+1;
      const Vec5f* full_ptr=full_img.ptr<const Vec5f>(r)+1;
      const Vec5f* full_ptr_r1=full_img.ptr<const Vec5f>(r+1)+1;
      Vec5f* dr_ptr=dr_img.ptr<Vec5f>(r)+1;
      Vec5f* dc_ptr=dc_img.ptr<Vec5f>(r)+1;

      for (int c=1; c<cols-1;
	     ++c, ++full_ptr_r0, ++full_ptr, ++full_ptr_r1,
	       ++dc_ptr, ++dr_ptr, ++mask_ptr){
	
	const Vec5f& point_r0=*full_ptr_r0;
	const Vec5f& point_r1=*full_ptr_r1;
	const Vec5f& point_c0=*(full_ptr-1);
	const Vec5f& point_c1=*(full_ptr+1);
	Vec5f& dr = *dr_ptr;
	Vec5f& dc = *dc_ptr;
	
	dr = .5*point_r1 - .5*point_r0;
	dc = .5*point_c1 - .5*point_c0;

	// here we ignore, clamp or suppress
	// the derivatives according to the selected policy
	float inorm2=dr[0]*dr[0]+dc[0]*dc[0];
	if (inorm2>i2) {
	  float nfactor=sqrt(i2/inorm2);
	  switch(_intensity_policy) {
	  case Suppress:
	    *mask_ptr=1;
	    continue;
	  case Clamp:
	    dr[0]*=nfactor;
	    dc[0]*=nfactor;
	    break;
	  default:;
	  }
	}
	
	float dnorm2=dr[1]*dr[1]+dc[1]*dc[1];
	if (dnorm2>d2) {
	  float nfactor=sqrt(d2/dnorm2);
	  switch(_depth_policy) {
	  case Suppress:
	    *mask_ptr=1;
	    continue;
	  case Clamp:
	    dr[1]*=nfactor;
	    dc[1]*=nfactor;
	    break;
	  default:;
	  }
	}

	float nnorm2=
	  dr[2]*dr[2]+dc[2]*dc[2]+
	  dr[3]*dr[3]+dc[3]*dc[3]+
	  dr[4]*dr[4]+dc[4]*dc[4];

	if (nnorm2>n2) {
	  float nfactor=sqrt(n2/nnorm2);
	  switch(_normals_policy) {
	  case Suppress:
	    *mask_ptr=1;
	    continue;
	  case Clamp:
	    dr[2]*=nfactor; dc[2]*=nfactor;
	    dr[3]*=nfactor; dc[3]*=nfactor;
	    dr[4]*=nfactor; dc[4]*=nfactor;
	    break;
	  default:;
	  }
	}
      }
    }
  }

  void PDPPyramidGenerator::compute() {
    using namespace std;
    using namespace srrg_core;

    if (!_rows || !_cols) {
      throw std::runtime_error("brother, remember you are gonna die!");
    }
    double start_method = srrg_core::getTime();

    prepareContainers();

    // compute Points_Image, i.e. Float3Image containing for each pixel
    // a 3d vector with the 3d point coordinates
    Float3Image points_image;
    computePointsImage(points_image,
		       _direction_vectors_image,
		       _depth_image,
		       _min_depth,
		       _max_depth);
    
    Float3Image normal_image, computed_normals;
    
    computeSimpleNormals(normal_image, points_image,
			 _normal_cross_region_size,
			 _normal_cross_region_size, _normal_max_endpoint_distance);
    
    normalBlur(computed_normals, normal_image,
	       _normal_blur_region_size);


    Float5Image source_full_image;
    foldFloat5Image(source_full_image, _gray_image, _depth_image, computed_normals);

    // iterate over _level_parameter_vector
    // double start_time = srrg_core::getTime();
    size_t num_levels=_pyramid_levels.size();
    for (size_t level_num=0; level_num<num_levels; ++level_num) {
      PDPPyramidLevel& pyr=_pyramid_levels[level_num];
      const Eigen::Matrix3f& K = pyr.camera_matrix;
      const float& fx = K(0, 0);
      const float& fy = K(1, 1);
      FloatImage& current_depth=pyr.depth;
      FloatImage& current_gray=pyr.gray;
      Float3Image& current_normals=pyr.normals;
      Float5Image& current_full_image = pyr.full;
      Float5Image& current_full_image_derivative_r = pyr.full_derivative_r;
      Float5Image& current_full_image_derivative_c = pyr.full_derivative_c;
      UnsignedCharImage& current_mask_image = pyr.mask;
      Cloud3D& current_cloud=pyr.cloud;
      const int scale=_level_parameter_vector[level_num].scale;
      if (scale != 1) {
	cv::Size level_size=current_gray.size();
	cv::resize(_gray_image, current_gray, level_size);
	cv::resize(_depth_image, current_depth, level_size);
	cv::resize(_mask_image, current_mask_image, level_size);
	Float3Image scaled_normals;
	cv::resize(computed_normals, scaled_normals, level_size);
	normalBlur(current_normals, scaled_normals,
		   _normal_cross_region_size/scale+1);
	foldFloat5Image(current_full_image, current_gray, current_depth, current_normals);
      } else {
	current_depth=_depth_image;
	current_gray=_gray_image;
	current_normals=computed_normals;
	current_full_image = source_full_image;
	current_mask_image = _mask_image;
      }

      computeDerivatives(pyr);
      makeCloud(current_cloud,
		current_full_image,
		_direction_vectors_pyramid[level_num],
		current_mask_image);
      
      if (_debug) {
	std::cerr << "|PDPPyramidGenerator|compute|Sobel|done|" << std::endl;
      }

      if (_debug) { cv::waitKey(1); }
    }

    double end_method = srrg_core::getTime();
  }

}  // namespace srrg_projective_icp
