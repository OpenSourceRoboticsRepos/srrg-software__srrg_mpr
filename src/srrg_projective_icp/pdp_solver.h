#pragma once
#include "pdp_defs.h"
#include "p3p_camera.h"

namespace srrg_projective_icp {

    /**
       Solver for point-to-camera problem.
       Implements a least squares solver using translation+euler angles as minimal parameterization
       A simple saturating robust kernel, and an adjustable damping coefficient;
       To use it:
       - create an object
       - initialize it passing:
         - the image points (that represent the measurements)
         - the world points (that represent the model)
         - A camera whose pose is initialized at initial_guess
       - call oneRound(<correspondences>) a bunch of times, with the correspondences returned by the finder;
         at each call, the solution will be subject to one ls operation
     */
    class PDPSolver{
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

        //! ctor
        PDPSolver();

//        //! init method, call it at the beginning
//        //! @param camera: the camera
//        //! @param world_points: the points of the world
//        //! @param image_points: the points of the reference
//        void init(const Camera& camera,
//                  const Vector3fVector& world_points,
//                  const Vector3fVector& world_points_normals,
//                  const Vector3fVector& image_points,
//                  const FloatImage& depth_image,
//                  const Float3Image& reference_depth_image_normals);

        //! init method, call it at the beginning
        //! @param camera: the camera
        //! @param world_points: the points of the world
        //! @param image_points: the points of the reference
        void init(const Camera& camera,
                  const Vector4fVector& world_points,
                  const Vector3fVector& world_points_normals,
                  const Vector4fVector& image_points,
                  const FloatImage& depth_image,
                  const FloatImage& color_image,
                  const Float3Image& reference_depth_image_normals);

        inline float kernelThreshold() const {return _kernel_thereshold;}

        inline void setKernelThreshold(float kernel_threshold)
        {_kernel_thereshold=kernel_threshold;}



        //! accessor to the camera
        const Camera& camera() const {return _camera;}

        //! chi square of the "good" points
        const float chiInliers() const {return _chi_inliers;}

        //! chi square of the "bad" points
        const float chiOutliers() const {return _chi_outliers;}

        //! number of inliers (an inlier is a point whose error is below kernel threshold)
        const int numInliers() const {return _num_inliers;}

        //! performs one iteration of optimization
        //! @param correspondences: the correspondences (first: measurement, second:model);
        //! param keep_outliers: if true, the outliers are considered in the optimization
        //! (but cut by the kernel)
        bool oneRound(bool keep_outliers);



    protected:

//        bool errorAndJacobian(Eigen::Vector4f& error,
//                              Matrix4_6f& jacobian,
//                              const Eigen::Vector3f& world_point,
//                              const Eigen::Vector3f& world_point_normal);

        bool errorAndJacobian(Vector5f& error,
                              Matrix5_6f& jacobian,
                              const Eigen::Vector4f& world_point,
                              const Eigen::Vector3f& world_point_normal);


        void linearize(bool keep_outliers);

        void computeFImage();
        void computeSobels();

        bool _stuff_done;
        Camera _camera;                  //< this will hold our state
        float _kernel_thereshold;        //< threshold for the kernel
        float _damping;                  //< damping, to slow the solution
        int _min_num_inliers;            //< if less inliers than this value, the solver stops
        const Vector4fVector* _world_points;
        const Vector3fVector* _world_points_normals;
        const Vector4fVector* _reference_image_points;
        const FloatImage* _reference_depth_image;
        const FloatImage* _reference_color_image;
        const Float3Image* _reference_depth_image_normals;
        const Float3Image* _point_directions;
        FloatImage _f_image;
        FloatImage _f_sobel_v;
        FloatImage _f_sobel_u;

        FloatImage _color_sobel_v;
        FloatImage _color_sobel_u;

        FloatImage _d_sobel_v;
        FloatImage _d_sobel_u;

        Float3Image _normal_sobel_u;
        Float3Image _normal_sobel_v;



        Matrix6f _H;
        Vector6f _b;
        float _chi_inliers;
        float _chi_outliers;
        int _num_inliers;
    };

}
