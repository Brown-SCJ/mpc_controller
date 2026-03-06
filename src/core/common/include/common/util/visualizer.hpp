/**
 * *********************************************************
 *
 * @file: visualizer.hpp
 * @brief: Contains visualization functions for ROS2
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
#ifndef COMMON__UTIL__VISUALIZER_HPP_  // ROS2风格保护宏
#define COMMON__UTIL__VISUALIZER_HPP_

// ROS2核心头文件
#include "rclcpp/rclcpp.hpp"  // 替换 ros/ros.h

// ROS2消息类型
#include "nav2_costmap_2d/costmap_2d.hpp"  // 替换 costmap_2d/costmap_2d.h
#include "tf2/LinearMath/Quaternion.h"
#include "nav_msgs/msg/path.hpp"           // 替换 nav_msgs/Path.h
#include "nav_msgs/msg/occupancy_grid.hpp" // 替换 nav_msgs/OccupancyGrid.h
#include "std_msgs/msg/color_rgba.hpp"     // 替换 std_msgs/ColorRGBA.h
#include "visualization_msgs/msg/marker.hpp" // 替换 visualization_msgs/Marker.h

// 项目内依赖（保持不变）
#include "common/geometry/point.h"
#include "common/structure/singleton.h"

namespace rmp {
namespace common {
namespace util {

class Visualizer {
public:
  using Line2d = std::pair<common::geometry::Point2d, common::geometry::Point2d>;
  using Lines2d = std::vector<Line2d>;

public:
  /**
   * @brief Publish path
   * @param plan planning path
   * @param publisher shared pointer to ROS2 publisher
   * @param frame_id frame ID
   */
  template <typename Point>
  static void publishPlan(
      const std::vector<Point>& plan, 
      const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr& publisher,
      const std::string& frame_id,
      const rclcpp::Logger& logger = rclcpp::get_logger("visualizer")) {
    
    auto path_msg = nav_msgs::msg::Path();
    path_msg.poses.resize(plan.size());
    path_msg.header.frame_id = frame_id;
    path_msg.header.stamp = rclcpp::Clock().now();  // 使用ROS2时钟

    for (size_t i = 0; i < plan.size(); i++) {
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, plan[i].theta());
      
      auto pose_stamped = geometry_msgs::msg::PoseStamped();
      pose_stamped.header.stamp = path_msg.header.stamp;
      pose_stamped.header.frame_id = frame_id;
      pose_stamped.pose.position.x = plan[i].x();
      pose_stamped.pose.position.y = plan[i].y();
      pose_stamped.pose.position.z = 0.0;
      pose_stamped.pose.orientation.x = q.getX();
      pose_stamped.pose.orientation.y = q.getY();
      pose_stamped.pose.orientation.z = q.getZ();
      pose_stamped.pose.orientation.w = q.getW();
      
      path_msg.poses[i] = pose_stamped;
    }

    if (publisher) {
      publisher->publish(path_msg);
    } else {
      RCLCPP_WARN(logger, "Path publisher is null in publishPlan");
    }
  }

  /**
   * @brief Publish expansion zone
   */
  template <typename Point>
  static void publishExpandZone(
      const std::vector<Point>& expand,
      const nav2_costmap_2d::Costmap2D* costmap,
      const rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr& publisher,
      const std::string& frame_id,
      const rclcpp::Logger& logger = rclcpp::get_logger("visualizer")) {
    
    if (!costmap || !publisher) {
      RCLCPP_ERROR(logger, "Costmap or publisher is null in publishExpandZone");
      return;
    }

    auto grid = nav_msgs::msg::OccupancyGrid();
    float resolution = costmap->getResolution();

    grid.header.frame_id = frame_id;
    grid.header.stamp = rclcpp::Clock().now();
    grid.info.resolution = resolution;
    grid.info.width = costmap->getSizeInCellsX();
    grid.info.height = costmap->getSizeInCellsY();

    double wx, wy;
    costmap->mapToWorld(0, 0, wx, wy);
    grid.info.origin.position.x = wx - resolution / 2;
    grid.info.origin.position.y = wy - resolution / 2;
    grid.info.origin.position.z = 0.0;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(grid.info.width * grid.info.height, 0);

    auto grid2index = [&](const Point& pt) {
      return static_cast<int>(pt.x()) +
             static_cast<int>(grid.info.width) * static_cast<int>(pt.y());
    };

    for (const auto& pt : expand) {
      int idx = grid2index(pt);
      if (idx >= 0 && idx < static_cast<int>(grid.data.size())) {
        grid.data[idx] = 50;
      }
    }

    publisher->publish(grid);
  }

  /**
   * @brief Publish points
   */
  template <typename Point>
  static void publishPoints(
      const std::vector<Point>& points,
      const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr& publisher,
      const std::string& frame_id,
      const std::string& ns,
      const std_msgs::msg::ColorRGBA& color = RED,
      double scale = 0.2,
      int type = SPHERE,
      const rclcpp::Logger& logger = rclcpp::get_logger("visualizer")) {
    
    if (!publisher) {
      RCLCPP_ERROR(logger, "Publisher is null in publishPoints");
      return;
    }

    auto marker = visualization_msgs::msg::Marker();
    marker.header.frame_id = frame_id;
    marker.header.stamp = rclcpp::Clock().now();
    marker.ns = ns;
    marker.id = 0;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;

    switch (type) {
      case CUBE:
        marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
        break;
      case SPHERE:
      default:
        marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    }

    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    marker.color = color;
    marker.points.reserve(points.size());

    for (const auto& pt : points) {
      geometry_msgs::msg::Point p;
      p.x = pt.x();
      p.y = pt.y();
      p.z = 0.0;
      marker.points.push_back(p);
    }

    if (!marker.points.empty()) {
      publisher->publish(marker);
    }
  }

  /**
   * @brief Publish lines (声明保持，在cpp中实现)
   */
  static void publishLines2d(
      const Lines2d& lines,
      const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr& publisher,
      const std::string& frame_id,
      const std::string& ns,
      const std_msgs::msg::ColorRGBA& color = RED,
      double scale = 0.2,
      const rclcpp::Logger& logger = rclcpp::get_logger("visualizer"));

private:
  // 颜色初始化辅助函数
  static std_msgs::msg::ColorRGBA _colorInit(double r, double g, double b, double a) {
    auto color = std_msgs::msg::ColorRGBA();
    color.r = r;
    color.g = g;
    color.b = b;
    color.a = a;
    return color;
  }

public:
  // 颜色常量（ROS2版本）
  static const std_msgs::msg::ColorRGBA RED;
  static const std_msgs::msg::ColorRGBA DARK_GREEN;
  static const std_msgs::msg::ColorRGBA PURPLE;
  static const std_msgs::msg::ColorRGBA LIGHT_PURPLE;
  static const std_msgs::msg::ColorRGBA LIGHT_ORANGE;
  
  enum MARKER_TYPE {
    CUBE = 0,
    SPHERE = 1,
  };
};

// 在类外定义静态成员常量
inline const std_msgs::msg::ColorRGBA Visualizer::RED = 
    Visualizer::_colorInit(1.0, 0.0, 0.0, 1.0);
inline const std_msgs::msg::ColorRGBA Visualizer::DARK_GREEN = 
    Visualizer::_colorInit(0.0, 0.5, 0.0, 1.0);
inline const std_msgs::msg::ColorRGBA Visualizer::PURPLE = 
    Visualizer::_colorInit(0.5, 0.0, 0.5, 1.0);
inline const std_msgs::msg::ColorRGBA Visualizer::LIGHT_PURPLE = 
    Visualizer::_colorInit(0.6, 0.6, 0.8, 1.0);
inline const std_msgs::msg::ColorRGBA Visualizer::LIGHT_ORANGE = 
    Visualizer::_colorInit(1.0, 0.6, 0.2, 1.0);

using VisualizerPtr = rmp::common::structure::Singleton<Visualizer>;

}  // namespace util
}  // namespace common
}  // namespace rmp

#endif  // COMMON__UTIL__VISUALIZER_HPP_
