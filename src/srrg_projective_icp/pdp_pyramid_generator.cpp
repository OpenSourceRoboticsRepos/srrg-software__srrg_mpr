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

  void PDPPyramidGenerator::WorkspaceEntry::resize(int rows, int cols){
    this->rows=rows;
    this->cols=cols;
    direction_vectors.create(rows,cols);
    intensity.create(rows,cols);
    depth.create(rows,cols);
    scaled_normals.create(rows,cols);
    normals.create(rows,cols);
  }

  
  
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
    cerr << "PREPARING CONTAINERS" << endl;
    if (_camera_matrix == Eigen::Matrix3f::Identity() || _rows == 0 || _cols == 0) {
      throw std::runtime_error("Cannot prepare containers.");
    }

    size_t num_levels=_level_parameter_vector.size();
    _pyramid_levels.resize(num_levels);
    _workspace.resize(num_levels);
    for (size_t level_num=0; level_num<num_levels; ++level_num) {
      const PDPLevelParameters& param=_level_parameter_vector[level_num];
      PDPPyramidLevel& level=_pyramid_levels[level_num];
      const float& camera_scaling = 1. / (float)param.scale;
      const float rows = camera_scaling * (float)_rows;
      const float cols = camera_scaling * (float)_cols;
      
      level=PDPPyramidLevel(rows,cols);
      Eigen::Matrix3f& scaled_K = level.camera_matrix;
      scaled_K=_camera_matrix; 
      scaled_K.block<2, 3>(0, 0) *= camera_scaling;
      scaled_K.row(2) << 0, 0, 1;
      
      WorkspaceEntry& ws=_workspace[level_num];
      ws.resize(rows, cols);
      srrg_core::initializePinholeDirections(ws.direction_vectors, scaled_K); 
    }
    _containers_ready = true;
    // compute image directions
    _direction_vectors_image.create(_rows, _cols);
    srrg_core::initializePinholeDirections(_direction_vectors_image, _camera_matrix); 

  }

  void PDPPyramidGenerator::computeDerivatives(PDPPyramidLevel&  pyr) {
    using namespace srrg_core;

    // these are for the normalization
    const float i2 = pow(_intensity_derivative_threshold,2);
    const float d2 = pow(_depth_derivative_threshold,2);
    const float n2 = pow(_depth_derivative_threshold,2);
    
    const int rows=pyr.rows;
    const int cols=pyr.cols;

    // we start from 1st row
    for (int r=1; r<rows-1; ++r){

      // fetch the row vectors
      // in the iteration below we start from the 1st column
      // so we increment the pointers by 1 

      unsigned char* mask_ptr=pyr.mask.ptr<unsigned char>(r)+1;
      PyramidImageEntry* entry_ptr_r0=pyr.pyramid_image.rowPtr(r-1)+1;
      PyramidImageEntry* entry_ptr=pyr.pyramid_image.rowPtr(r)+1;
      PyramidImageEntry* entry_ptr_r1=pyr.pyramid_image.rowPtr(r+1)+1;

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
	  switch(_intensity_policy) {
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
	  switch(_depth_policy) {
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
	  switch(_normals_policy) {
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
      const PyramidImageEntry* entry_ptr = pyr.pyramid_image.rowPtr(r);
      const cv::Vec3f* dir_ptr=direction_vectors.ptr<const cv::Vec3f>(r);
      for (int c=0; c<cols; ++c, ++entry_ptr, ++dir_ptr) {
	if (!mask_ptr || !*mask_ptr){
	  const PyramidImageEntry& entry = *entry_ptr;
	  srrg_core::RichPoint3D& cloud_point = pyr.cloud[num_points];
	  Eigen::Map<const Eigen::Vector3f> dir(&((*dir_ptr)[0]));
	  const float& intensity=entry.point(0);
	  const float& depth=entry.point(1);
	  const Eigen::Vector3f& normal=entry.point.block<3,1>(2,0);
	  cloud_point=srrg_core::RichPoint3D(dir*depth,
					     normal,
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
      WorkspaceEntry& ws=_workspace[level_num];
      cv::Size level_size(pyr.cols, pyr.rows);
      Cloud3D& current_cloud=pyr.cloud;
      const int scale=_level_parameter_vector[level_num].scale;
      if (scale != 1) {
	cv::resize(_gray_image,  ws.intensity, level_size);
	cv::resize(_depth_image, ws.depth, level_size);
	cv::resize(_mask_image, pyr.mask, level_size);
	cv::resize(computed_normals, ws.scaled_normals, level_size);
	normalBlur(ws.normals, ws.scaled_normals,
		   _normal_cross_region_size/scale+1);
      } else {
	ws.depth     = _depth_image;
	ws.intensity = _gray_image;
	ws.normals   = computed_normals;
	pyr.mask      = _mask_image;
      }
      pyr.initialize(ws.intensity, ws.depth, ws.normals);
      computeDerivatives(pyr);

      makeCloud(pyr, ws.direction_vectors);
    }

    double end_method = srrg_core::getTime();
  }

}  // namespace srrg_projective_icp
