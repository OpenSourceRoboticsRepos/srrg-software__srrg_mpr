#include "p3p_camera.h"

namespace srrg_projective_icp {
    Camera::Camera(int rows,
                   int cols,
                   const Eigen::Matrix3f& camera_matrix,
                   const Eigen::Isometry3f& world_to_camera_pose):
            _rows(rows),
            _cols(cols),
            _camera_matrix(camera_matrix),
            _inverse_camera_matrix(camera_matrix.inverse()),
            _world_to_camera_pose(world_to_camera_pose){

        _image_directions.create(rows, cols);

    }


    int Camera::projectPoints(Vector2fVector& image_points,
                              const Vector3fVector& world_points,
                              bool keep_indices){
        image_points.resize(world_points.size());
        int num_image_points=0;
        const Eigen::Vector2f point_outside(-1,-1);
        int num_points_inside=0;
        for(size_t i=0; i<world_points.size(); i++){
            const Eigen::Vector3f world_point=world_points[i];
            Eigen::Vector2f& image_point=image_points[num_image_points];
            bool is_inside=projectPoint(image_point,world_point);
            if (is_inside)
                num_points_inside++;
            else
                image_point=point_outside;
            if (keep_indices||is_inside){
                num_image_points++;
            }
        }
        image_points.resize(num_image_points);
        return num_points_inside;
    }


    int Camera::projectPoints(Vector3fVector& image_points,
                              const Vector3fVector& world_points,
                              bool keep_indices){
        image_points.resize(world_points.size());
        int num_image_points=0;
        const Eigen::Vector3f point_outside(-1,-1,10);
        int num_points_inside=0;
        for(size_t i=0; i<world_points.size(); i++){
            const Eigen::Vector3f world_point=world_points[i];
            Eigen::Vector3f& image_point=image_points[num_image_points];
            bool is_inside=projectPoint(image_point,world_point);
            if (is_inside)
                num_points_inside++;
            else
                image_point=point_outside;
            if (keep_indices||is_inside){
                num_image_points++;
            }
        }
        image_points.resize(num_image_points);
        return num_points_inside;
    }

    int Camera::projectPoints(Vector4fVector& image_points,
                              const Vector4fVector& world_points,
                              bool keep_indices){
        image_points.resize(world_points.size());
        int num_image_points=0;
        const Eigen::Vector4f point_outside(-1,-1,10,255);
        int num_points_inside=0;
        for(size_t i=0; i<world_points.size(); i++){
            const Eigen::Vector4f world_point=world_points[i];
            Eigen::Vector4f& image_point=image_points[num_image_points];
            bool is_inside=projectPoint(image_point,world_point);
            if (is_inside)
                num_points_inside++;
            else
                image_point=point_outside;
            if (keep_indices||is_inside){
                num_image_points++;
            }
        }
        image_points.resize(num_image_points);
        return num_points_inside;
    }

    void Camera::updateImageDirections(){
        //highly inefficient
        int k=0;
        for(int r=0; r< _rows; ++r){
            for(int c=0; c< _cols; ++c){
                Eigen::Vector3f image_point_direction = (_inverse_camera_matrix * Eigen::Vector3f(r,c,1)).normalized();
                cv::Vec3f cv_direction;
                cv_direction[0] = image_point_direction.x();
                cv_direction[1] = image_point_direction.y();
                cv_direction[2] = image_point_direction.z();
                _image_directions.at<cv::Vec3f>(r,c) = cv_direction;
            }
        }
    }


}
