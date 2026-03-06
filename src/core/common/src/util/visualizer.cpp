/**
 * *********************************************************
 *
 * @file: visualizer.cpp
 * @brief: Implementation of visualization functions for ROS2
 * @author: Yang Haodong
 * @date: 2024-09-24
 * @version: 2.0 (ROS2 Migration)
 *
 * Copyright (c) 2024, Yang Haodong.
 * All rights reserved.
 *
 * --------------------------------------------------------
 *
 * ********************************************************
 */

#include "common/util/visualizer.hpp"
#include <memory>

namespace rmp {
namespace common {
namespace util {

// 定义静态成员常量（必须在cpp文件中定义）
/* const std_msgs::msg::ColorRGBA Visualizer::RED = Visualizer::_colorInit(1.0, 0.0, 0.0, 1.0);
const std_msgs::msg::ColorRGBA Visualizer::DARK_GREEN = Visualizer::_colorInit(0.0, 0.5, 0.0, 1.0);
const std_msgs::msg::ColorRGBA Visualizer::PURPLE = Visualizer::_colorInit(0.5, 0.0, 0.5, 1.0);
const std_msgs::msg::ColorRGBA Visualizer::LIGHT_PURPLE = Visualizer::_colorInit(0.6, 0.6, 0.8, 1.0);
const std_msgs::msg::ColorRGBA Visualizer::LIGHT_ORANGE = Visualizer::_colorInit(1.0, 0.6, 0.2, 1.0); */

void Visualizer::publishLines2d(
    const Lines2d& lines,
    const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr& publisher,
    const std::string& frame_id,
    const std::string& ns,
    const std_msgs::msg::ColorRGBA& color,
    double scale,
    const rclcpp::Logger& logger) {
  
  if (!publisher) {
    RCLCPP_ERROR(logger, "Publisher is null in publishLines2d");
    return;
  }

  auto marker = visualization_msgs::msg::Marker();
  marker.header.frame_id = frame_id;
  marker.header.stamp = rclcpp::Clock().now();
  marker.ns = ns;
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;

  marker.scale.x = scale;
  marker.color = color;

  marker.points.reserve(lines.size() * 2);
  for (const auto& line : lines) {
    geometry_msgs::msg::Point p1, p2;
    p1.x = line.first.x();
    p1.y = line.first.y();
    p1.z = 0.0;
    p2.x = line.second.x();
    p2.y = line.second.y();
    p2.z = 0.0;
    marker.points.push_back(p1);
    marker.points.push_back(p2);
  }

  if (!marker.points.empty()) {
    publisher->publish(marker);
  }
}

}  // namespace util
}  // namespace common
}  // namespace rmp
