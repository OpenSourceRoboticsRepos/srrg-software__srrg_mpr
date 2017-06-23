#include "cv_display_utils.h"

namespace srrg_projective_icp {

  void assembleErrorImage(Float3Image& image3_dst, const Float5Image& error_image) {
    int rows=error_image.rows;
    int cols=error_image.cols;
    cv::Mat intensity_depth=image3_dst(cv::Rect(0,0,cols*2,rows));
    cv::Mat normals=image3_dst(cv::Rect(2*cols, 0, cols, rows));

    cv::Mat image_dst;
    std::vector<cv::Mat> splitted_img;
    cv::split(error_image, splitted_img);
  
    std::vector<cv::Mat> normal_splitted;
    normal_splitted.resize(3);
    normal_splitted[0] = splitted_img[2] + 0.5f;
    normal_splitted[1] = splitted_img[3] + 0.5f;
    normal_splitted[2] = splitted_img[4] + 0.5f;
    cv::Mat normal_image;
    cv::merge(normal_splitted, normal_image);
    cv::hconcat(splitted_img[0] + 0.5f, splitted_img[1] + 0.5f , image_dst); // horizontal
  			       
  
    Float3Image image_dst_replicated_channels;
    std::vector<cv::Mat> image_dst_replicated(3);
    image_dst_replicated[0] = image_dst;
    image_dst_replicated[1] = image_dst;
    image_dst_replicated[2] = image_dst;
    cv::merge(image_dst_replicated, image_dst_replicated_channels);

    image_dst_replicated_channels.copyTo(intensity_depth);
    normal_image.copyTo(normals);
  }

  void assemblePyramidImages(Float3Image& image3_dst,
			     const Float5Image& image,
			     const Float5Image& sobel_row_image,
			     const Float5Image& sobel_col_image,
			     const string& image_name = "INPUT") {
    cv::Mat image_dst;
    std::vector<cv::Mat> splitted_img;
    cv::split(image, splitted_img);
    //cv::imshow("INPUT intensity", splitted_img[0]);
    // cv::imshow("INPUT depth", splitted_img[1]);
    std::vector<cv::Mat> normal_splitted;
    normal_splitted.resize(3);
    normal_splitted[0] = splitted_img[2] + .5f;
    normal_splitted[1] = splitted_img[3] + .5f;
    normal_splitted[2] = splitted_img[4] + .5f;
    cv::Mat normal_image;
    cv::merge(normal_splitted, normal_image);
    //cv::imshow("INPUT normals", normal_image);
    cv::hconcat(splitted_img[0], splitted_img[1] / 3.0f, image_dst); // horizontal
    //  cv::imshow("composite", image_dst);

    cv::Mat sobel_row_dst;
    std::vector<cv::Mat> splitted_sobel_row_img;
    cv::split(sobel_row_image, splitted_sobel_row_img);
    //  cv::imshow("INPUT sobel row intensity", splitted_sobel_row_img[0]);
    //cv::imshow("INPUT sobel row depth", splitted_sobel_row_img[1]);
    std::vector<cv::Mat> normal_sobel_row_splitted;
    normal_sobel_row_splitted.resize(3);
    normal_sobel_row_splitted[0] = splitted_sobel_row_img[2] + 0.5f;
    normal_sobel_row_splitted[1] = splitted_sobel_row_img[3] + 0.5f;
    normal_sobel_row_splitted[2] = splitted_sobel_row_img[4] + 0.5f;
    cv::Mat normal_sobel_row_image;
    cv::merge(normal_sobel_row_splitted, normal_sobel_row_image);
    cv::hconcat(splitted_sobel_row_img[0]  + 0.5f, splitted_sobel_row_img[1]  + 0.5f, sobel_row_dst);
    //cv::imshow("INPUT sobel row normals", normal_sobel_row_image);

    cv::Mat sobel_col_dst;
    std::vector<cv::Mat> splitted_sobel_col_img;
    cv::split(sobel_col_image, splitted_sobel_col_img);
    //cv::imshow("INPUT sobel col intensity", splitted_sobel_col_img[0]);
    //cv::imshow("INPUT sobel col depth", splitted_sobel_col_img[1]);
    std::vector<cv::Mat> normal_sobel_col_splitted;
    normal_sobel_col_splitted.resize(3);
    normal_sobel_col_splitted[0] = splitted_sobel_col_img[2] + 0.5f;
    normal_sobel_col_splitted[1] = splitted_sobel_col_img[3] + 0.5f;
    normal_sobel_col_splitted[2] = splitted_sobel_col_img[4] + 0.5f;
    cv::Mat normal_sobel_col_image;
    cv::merge(normal_sobel_col_splitted, normal_sobel_col_image);
    cv::hconcat(splitted_sobel_col_img[0] + 0.5f, splitted_sobel_col_img[1]  + 0.5f, sobel_col_dst);
    //cv::imshow("INPUT sobel col normals", normal_sobel_col_image);

    cv::vconcat(image_dst, sobel_row_dst, image_dst);
    cv::vconcat(image_dst, sobel_col_dst, image_dst);
    //  cv::imshow("INPUT",image_dst);

    Float3Image image_dst_replicated_channels;
    std::vector<cv::Mat> image_dst_replicated(3);
    image_dst_replicated[0] = image_dst;
    image_dst_replicated[1] = image_dst;
    image_dst_replicated[2] = image_dst;
    cv::merge(image_dst_replicated, image_dst_replicated_channels);

    cv::vconcat(normal_image, normal_sobel_row_image, image3_dst);
    cv::vconcat(image3_dst, normal_sobel_col_image, image3_dst);

    cv::hconcat(image_dst_replicated_channels, image3_dst, image3_dst);
  }
}
