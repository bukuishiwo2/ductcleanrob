#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

// nav2_map_server 相关头文件
#include "nav2_map_server/map_saver.hpp"
#include "nav2_map_server/map_io.hpp"
#include "nav2_map_server/map_mode.hpp"

int main(int argc, char ** argv)
{
  // 初始化 ROS2
  rclcpp::init(argc, argv);
  auto logger = rclcpp::get_logger("map_saver_cpp");

  // ==== 1. 配置保存参数，相当于命令行里的 -f 和 --fmt 等 ====
  nav2_map_server::SaveParameters save_params;
  // 对应 -f /data/ductcleanrob/src/data/office
  // 注意：不要写扩展名，MapSaver 会自动加 .yaml 和 .png
  save_params.map_file_name   = "/data/ductcleanrob/src/data/maps/office_node";
  // 对应 --fmt png
  save_params.image_format    = "png";
  // 这两个就是 map_saver_cli 默认值，对应 --free / --occ
  save_params.free_thresh     = 0.25;   // 空闲阈值
  save_params.occupied_thresh = 0.65;   // 占用阈值
  // 和 CLI 一样，用三值模式
  save_params.mode            = nav2_map_server::MapMode::Trinary;

  // ==== 2. 创建 MapSaver，并调用 saveMapTopicToFile() ====
  int retcode = 0;
  try {
    // 和 map_saver_cli 里写法一样
    auto map_saver = std::make_shared<nav2_map_server::MapSaver>();

    // 手动调用 on_configure，让 lifecycle node 进入配置状态
    map_saver->on_configure(rclcpp_lifecycle::State());

    // 对应命令行里的 -t /map
    const std::string map_topic = "/map";

    RCLCPP_INFO(
      logger, "Saving map from topic '%s' to file '%s' (format: %s)",
      map_topic.c_str(), save_params.map_file_name.c_str(),
      save_params.image_format.c_str());

    bool ok = map_saver->saveMapTopicToFile(map_topic, save_params);
    if (ok) {
      RCLCPP_INFO(logger, "Map saved successfully.");
      retcode = 0;
    } else {
      RCLCPP_ERROR(logger, "Failed to save map.");
      retcode = 1;
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "Exception while saving map: %s", e.what());
    retcode = -1;
  }

  rclcpp::shutdown();
  return retcode;
}
