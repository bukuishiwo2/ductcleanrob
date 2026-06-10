#include "opencv_depth/depth_process.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#include <string>

namespace duct_opencv_depth
{

  // 小工具：字符串转枚举（大小写不敏感）
static KernelType parseKernelType(const std::string& s_in) {
  std::string s = s_in;
  std::transform(s.begin(), s.end(), s.begin(), ::tolower);
  if (s=="gaussian") return KernelType::Gaussian;
  if (s=="box" || s=="average" || s=="mean") return KernelType::Box;
  if (s=="median" || s=="medianBlur") return KernelType::Median;
  if (s=="laplacian" || s=="laplace") return KernelType::Laplacian;
  return KernelType::UNKNOWN;
}  // parseKernelType()



DepthProcess::DepthProcess(const rclcpp::NodeOptions & options) : Node("depth_process", options)
{
  this->declare_parameter<std::string>("depth_image_topic", "/camera/depth/image_raw");
  this->declare_parameter<std::string>("depth_image_pub_topic", "/camera/depth/image_raw_filtered");
  this->declare_parameter<std::string>("depth_image_pub_topic4rviz2", "/camera/depth/image_raw_filtered4rviz2");
  this->declare_parameter<double>("extra_scale", 1.0);
  this->declare_parameter<double>("range_min_m", 0.26); // 官方文档数据
  this->declare_parameter<double>("range_max_m", 3.0);  // 官方文档数据
  this->declare_parameter<std::vector<std::string>>("kernel_types", {"Gaussian"}); // Gaussian, Box
  this->declare_parameter<std::vector<int>>("kernel_sizes",{7, 5}); 
  this->declare_parameter<std::vector<double>>("sigma", {1.2, 0.0}); 
  this->declare_parameter<int>("filtered_time", 2); 
  this->declare_parameter<bool>("pub_img_m", true);
  this->declare_parameter<bool>("show_steps_img", false);
  
  
  this->get_parameter("depth_image_topic", depth_image_topic_);
  this->get_parameter("depth_image_pub_topic", depth_image_pub_topic_);
  this->get_parameter("depth_image_pub_topic4rviz2", depth_image_pub_topic4rviz2_);
  this->get_parameter("extra_scale", extra_scale_);
  this->get_parameter("range_min_m", range_min_m_);
  this->get_parameter("range_max_m", range_max_m_);
  this->get_parameter("sigma", sigma_);
  this->get_parameter("kernel_types", kernel_types_); // Gaussian, Box
  this->get_parameter("kernel_sizes", kernel_sizes_);
  this->get_parameter("filtered_time", filtered_time_); 
  this->get_parameter("pub_img_m", pub_img_m_); 
  this->get_parameter("show_steps_img", show_steps_img_); 
  


  auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
  depth_image_sub_ = create_subscription<sensor_msgs::msg::Image>(
                      depth_image_topic_, qos, std::bind(&DepthProcess::DepthImage_CallBack, 
                                                        this,  std::placeholders::_1));
  
  auto pub_qos = rclcpp::SensorDataQoS();
  auto pub_qos_rviz2 = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
  depth_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(depth_image_pub_topic_, pub_qos);
  depth_image_pub4rviz2_ = this->create_publisher<sensor_msgs::msg::Image>(depth_image_pub_topic4rviz2_, pub_qos_rviz2);

  for (size_t i = 0; i < kernel_types_.size(); ++i) {
    auto k = kernel_types_[i];
    RCLCPP_INFO(this->get_logger(), "Kernel %zu: type=%s", i, k.c_str());
}
                      
}  //  DepthProcess()

void DepthProcess::DepthImage_CallBack(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{

  RCLCPP_INFO(this->get_logger(), "Received depth image: %dx%d, encoding=%s",
              msg->width, msg->height, msg->encoding.c_str());
  
  // 转opencv格式
  cv_bridge::CvImageConstPtr cv_ptr;
  try{
    cv_ptr = cv_bridge::toCvShare(msg, msg->encoding);
  } catch (cv_bridge::Exception &ex) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", ex.what());
      return;
  }  // try-catch

  cv::Mat depth_m;
  const auto& encode = msg->encoding;
  if(encode == sensor_msgs::image_encodings::TYPE_16UC1) {
    cv_ptr->image.convertTo(depth_m, CV_32FC1, 0.001*extra_scale_);  // 16位无符号整数转32位浮点数，单位从mm转换为m
    RCLCPP_INFO(this->get_logger(), "Converted 16UC1 depth image to 32FC1, Original scale in mm, new scale in m.");
  } else if(encode == sensor_msgs::image_encodings::TYPE_32FC1) {
    cv_ptr->image.convertTo(depth_m, CV_32FC1, extra_scale_);  // 32位浮点数直接缩放
    RCLCPP_INFO(this->get_logger(), "Converted 32FC1 depth image to 32FC1, scale is %f.", extra_scale_);
  } else {
    RCLCPP_ERROR(this->get_logger(), "Unsupported depth image encoding: %s", encode.c_str());
    return;
  }
  
  if(show_steps_img_){
    cv::Mat vis = visualize_depth_image(depth_m, range_min_m_, range_max_m_);
    cv::imshow("Original Depth Image Visualization", vis);
    cv::waitKey(1);
  }

  // 卷积滤波函数  -- 已封装 runFiltered2D()
  cv::Mat depth_filtered_multi_filter = runFiltered2D(depth_m, kernel_types_, kernel_sizes_, sigma_, 
                                         range_min_m_, range_max_m_, filtered_time_, show_steps_img_);

  // // 计算差异
  // // cv::Mat diff; cv::absdiff(depth_filtered, depth_m, diff);
  // // double minD, maxD; cv::minMaxLoc(diff, &minD, &maxD);
  // // RCLCPP_INFO(this->get_logger(), "absdiff: min=%.6f m, max=%.6f m", minD, maxD);
  
  if (pub_img_m_) {
    // 发布depth_img_out  发布就是 32FC1（米）
    auto depth_img_out = cv_bridge::CvImage(msg->header, sensor_msgs::image_encodings::TYPE_32FC1, 
                                            depth_filtered_multi_filter).toImageMsg();
    depth_image_pub_->publish(*depth_img_out);
    depth_image_pub4rviz2_->publish(*depth_img_out);
    RCLCPP_INFO(this->get_logger(), "Published filtered depth image in meters.");
  } else {
    // 发布depth_img_out_mm  发布就是 16UC1（毫米）
    cv::Mat depth_filtered_multi_filter_mm;
    depth_filtered_multi_filter.convertTo(depth_filtered_multi_filter_mm, CV_16UC1, 1000.0); // 转回mm的16位无符号整数
    auto depth_img_out_mm = cv_bridge::CvImage(msg->header, sensor_msgs::image_encodings::TYPE_16UC1, 
                                               depth_filtered_multi_filter_mm).toImageMsg();
    depth_image_pub_->publish(*depth_img_out_mm);
    depth_image_pub4rviz2_->publish(*depth_img_out_mm);
    RCLCPP_INFO(this->get_logger(), "Published filtered depth image in millimeters.");
  } // if -- else publish
  
  return;


}  // DepthImage_CallBack()

DepthProcess::~DepthProcess()
{
  cv::destroyAllWindows();
  return;
}  // ~DepthProcess()

cv::Mat duct_opencv_depth::DepthProcess::visualize_depth_image(const cv::Mat& depth_m, 
                    double range_min_m_, double range_max_m_)
{
  cv::Mat vis8, vis;
  // 有效像素掩码
  cv::Mat valid = (depth_m > 0) & (depth_m >= range_min_m_) & (depth_m <= range_max_m_);
  cv::Mat clip = depth_m.clone();
  clip.setTo(0, ~valid);  // 非有效区域置为0  
  cv::Mat norm = (clip - range_min_m_) * (255.0 / std::max(1e-6, (range_max_m_ - range_min_m_)));
  norm.setTo(0, ~valid);    // 无效统一映射为 0（之后会变成黑色）
  norm.convertTo(vis8, CV_8U);
  cv::applyColorMap(vis8, vis, cv::COLORMAP_JET);
  
  // 无效像素设为黑色（colormap 的 0 是深蓝，为了更醒目改成黑）
  vis.setTo(cv::Vec3b(0,0,0), ~valid);

  return vis;
}  // visualize_depth_image()

cv::Mat DepthProcess::filter2d_depth(const cv::Mat& depth_m, const cv::Mat& kernel,
                                                        double range_min_m_, double range_max_m_,                                                      
                                                        double eps , int border )
{
  CV_Assert(depth_m.type()==CV_32FC1 && kernel.type()==CV_32F);
  // void filter2D(InputArray src, OutputArray dst, int ddepth,
  //             InputArray kernel, Point anchor = Point(-1,-1),
  //             double delta = 0, int borderType = BORDER_DEFAULT);
  // src: 输入图像;
  // dst: 输出图像;
  // ddepth: 输出图像的数据深度, -1 表示与输入图像相同;
  // kernel: 卷积核矩阵;
  // anchor: 卷积核的锚点，默认中心;
  // delta: 每个像素值计算后加上的偏移量; 
  // borderType: 边界填充方式. 
  

  // 有效掩膜：>0 且非 NaN
  cv::Mat valid = (depth_m > 0) & (depth_m == depth_m) & 
                  (depth_m >= range_min_m_) & (depth_m <= range_max_m_);   // valid 里有效像素 = 255，无效 = 0
  cv::Mat w;
  valid.convertTo(w, CV_32F, 1.0f/255.0f);  // bool -> float  1=有效,0=无效, valid转成w，对齐后续计算数据类型
  cv::Mat z = depth_m.mul(w);  // 无效区域置为0
  
  // 数值与权重分别卷积
  cv::Mat num, den, out;
  cv::filter2D(z, num, -1, kernel, cv::Point(-1,-1), 0.0, border); // 数据卷积
  cv::filter2D(w, den, -1, kernel, cv::Point(-1,-1), 0.0, border); // 权重卷积，只取有效像素的权重和

  // // 归一化
  cv::divide(num, den + (float)eps, out, 1.0, CV_32F);  // eps防止除以0  运算处理：num/den
  out.setTo(0.0f, den < eps);   // 没有任何有效权重的地方仍视为无效=0
  return out;
}  // filter2d_depth()


// 生成 CV_32F 的核
cv::Mat DepthProcess::MakeKernel(int k, std::string kernel_type_, 
                                 double sigma) 
{
  k = (k % 2) ? k : k + 1;
  k = std::max(3, k);
  // 线性滤波
  switch (parseKernelType(kernel_type_)) {
    case KernelType::Gaussian: {
      // 高斯滤波
      if (sigma <= 0.0) sigma = 0.33 * k;
      // CV_32F意味着单位为米 
      cv::Mat g = cv::getGaussianKernel(k, sigma, CV_32F);
      return g * g.t();
    }
    case KernelType::Box: {
      // 均值滤波
      cv::Mat kernelBlur = cv::Mat::ones(k, k, CV_32F)/(float)(k*k);
      return kernelBlur;
    }
    case KernelType::Laplacian:{
      // 拉普拉斯滤波
      if (k != 3) {
        RCLCPP_WARN(rclcpp::get_logger("DepthProcess"), 
                    "Laplacian kernel size must be 3. Given %d, using 3 instead.", k);
        k = 3;
      }
      cv::Mat Lap = (cv::Mat_<float>(3,3) << 0, 1, 0,
                                                   1,-4, 1,
                                                   0, 1, 0);
      return Lap;
    }
    //  非线性滤波
    case KernelType::Median: {
      RCLCPP_INFO(rclcpp::get_logger("DepthProcess"), 
                  "Median kernel type does not require kernel matrix. Returning empty matrix.");
      return cv::Mat(); // Median does not use a kernel matrix
    }

    // 无效类型
    case KernelType::UNKNOWN: {
      RCLCPP_INFO(rclcpp::get_logger("DepthProcess"), 
                  "Unknown kernel type: %s. Initial Kernel failed.", kernel_type_.c_str());
      return cv::Mat();
    }

    default:
      RCLCPP_INFO(rclcpp::get_logger("DepthProcess"), 
                  "Unknown kernel type: %s. fallback to Gaussian.", kernel_type_.c_str());
      double sigma_new = (sigma > 0.0) ? sigma : 0.33 * k;
      cv::Mat g = cv::getGaussianKernel(k, sigma_new, CV_32F);
      return g * g.t();
  }

} // MakeKernel()


cv::Mat DepthProcess::runFiltered2D(const cv::Mat& depth_m, 
                                    const std::vector<std::string>& kernel_types,
                                    const std::vector<int64_t>& kernel_sizes,
                                    const std::vector<double>& sigma, 
                                    double range_min_m, double range_max_m,
                                    int filtered_time, 
                                    bool show_steps_img)
{
  // 参数检查
  if(kernel_types.empty()){
    RCLCPP_WARN(this->get_logger(), "No kernel types specified. Returning original depth image.");
    return depth_m.clone();
  }  // if

  if(filtered_time != static_cast<int>(kernel_types.size()) || 
     filtered_time != static_cast<int>(kernel_sizes.size()) ||
     filtered_time != static_cast<int>(sigma.size())){
    RCLCPP_WARN(this->get_logger(), 
                "Filtered time does not match kernel types, sigma or sizes count. Returning original depth image.");
    return depth_m.clone();
  }  // if


  cv::Mat cur = depth_m.clone();

  for(int i = 0; i < filtered_time; ++i){
    auto kt = kernel_types[i];
    int kernelSize = kernel_sizes[i];
    double sigMa = sigma[i];
    if (parseKernelType(kt) == KernelType::Median) {
      // 中值滤波 -- 非线性
      int k = (kernelSize % 2) ? kernelSize : kernelSize + 1; // k 必须是奇数且>=3
      cv::Mat cur_mm;
      cur.convertTo(cur_mm, CV_16UC1, 1000.0); // 转成mm的16位无符号整数
      cv::medianBlur(cur_mm, cur_mm, std::max(3, k)); 
      cur_mm.convertTo(cur, CV_32FC1, 1.0/1000.0); // 转回m的32位浮点数

    } else {
      // 线性滤波
      cv::Mat kernel = MakeKernel(kernelSize, kt, sigMa);
      cur = filter2d_depth(cur, kernel, range_min_m, range_max_m, 1e-6, cv::BORDER_REPLICATE);
    }  // if -- else
    
    // 显示
    if(show_steps_img){
      cv::Mat vis = visualize_depth_image(cur, range_min_m, range_max_m);
      std::string win_name = "After_" + std::to_string(i+1) + "-" + kt + "_filter";
      cv::imshow(win_name, vis);
      cv::waitKey(1);
    }  // if

  }  // for

  return cur;

}  // runFiltered2D()

}   // namespace duct_opencv_depth

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<duct_opencv_depth::DepthProcess>(rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}