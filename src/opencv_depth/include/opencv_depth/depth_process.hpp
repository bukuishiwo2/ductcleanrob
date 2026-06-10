#pragma once
#include "rclcpp/rclcpp.hpp"
#include <opencv2/opencv.hpp>
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "cv_bridge/cv_bridge.h"
#include <chrono>

namespace duct_opencv_depth
{

enum class KernelType { Gaussian, Box, Median, Laplacian, UNKNOWN };



class DepthProcess : public rclcpp::Node
{
public:

  DepthProcess(const rclcpp::NodeOptions & options);
  ~DepthProcess();
  void DepthImage_CallBack(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  cv::Mat visualize_depth_image(const cv::Mat& depth_clip, 
                    double range_min_m_, double range_max_m_);
  cv::Mat filter2d_depth(const cv::Mat& depth_m, const cv::Mat& kernel,
                       double range_min_m_, double range_max_m_,
                       double eps = 1e-6, int border = cv::BORDER_DEFAULT);
  cv::Mat MakeKernel(int k, std::string kernel_type_, 
                     double sigma = 1.2);
  cv::Mat runFiltered2D(const cv::Mat& depth_m,
                        const std::vector<std::string>& kernel_types,
                        const std::vector<int64_t>& kernel_sizes, 
                        const std::vector<double>& sigma, 
                        double range_min_m, double range_max_m,
                        int filtered_time, 
                        bool show_steps_img = false);


private:
  std::string depth_image_topic_;
  std::string depth_image_pub_topic_;
  std::string depth_image_pub_topic4rviz2_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_image_pub4rviz2_;

  double extra_scale_;        // 额外缩放
  double range_min_m_;        // 显示/裁剪下限（m）
  double range_max_m_;        // 显示/裁剪上限（m）
  std::vector<int64_t> kernel_sizes_;   // 卷积核大小  整数参数（含数组）内部类型是 int64
  std::vector<double> sigma_;    // 高斯卷积核标准差
  std::vector<std::string> kernel_types_; // 卷积核类型：Gaussian, Box, UNKNOWN
  uint8_t filtered_time_; // 滤波次数
  bool pub_img_m_; // 发布的图像是米制还是毫米制
  bool show_steps_img_ = false; // 显示中间步骤图像


};  // DepthProcess
}  // namespace duct_opencv_depth
