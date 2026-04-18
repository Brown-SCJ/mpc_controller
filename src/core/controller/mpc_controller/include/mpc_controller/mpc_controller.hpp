/**
 * *********************************************************
 *
 * @file: mpc_controller.hpp
 * @brief: Contains the model predicted control (MPC) local controller class for ROS2
 * @author: Yang Haodong
 * @date: 2024-01-31
 * @version: 2.0 (ROS2 Migration)
 *
 * Copyright (c) 2024, Yang Haodong.
 * All rights reserved.
 *
 * --------------------------------------------------------
 *
 * ********************************************************
 */
#ifndef MPC_CONTROLLER__MPC_CONTROLLER_HPP_
#define MPC_CONTROLLER__MPC_CONTROLLER_HPP_

// ROS2核心头文件
#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

// ROS2消息类型
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker.hpp"

// 项目内依赖
#include "controller/controller.hpp"                     // 基类Controller
#include "common/geometry/point.h"
// MPC计算库
#include <Eigen/Dense>

#include <visualization_msgs/msg/marker_array.hpp> 

namespace rmp {
namespace controller {

class MPCController : public Controller {
public:
  /**
   * @brief Construct a new MPC controller object
   */
  MPCController();

  /**
   * @brief Destroy the MPC controller object
   */
  ~MPCController() = default;

  /**
   * @brief ROS2 Lifecycle: Configuration
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & parent,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros) override;

  /**
   * @brief ROS2 Lifecycle: Cleanup
   */
  void cleanup() override;

  /**
   * @brief ROS2 Lifecycle: Activation
   */
  void activate() override;

  /**
   * @brief ROS2 Lifecycle: Deactivation
   */
  void deactivate() override;

  /**
   * @brief Set the plan that the controller is following
   */
  void setPlan(const nav_msgs::msg::Path & path) override;

  /**
   * @brief Set speed limit
   */
  //void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  /**
   * @brief Compute velocity commands
   */
  // 重要修正：添加第三个参数 goal_checker
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity) override;
    // nav2_core::GoalChecker * goal_checker) override;

  /**
   * 注意：基类中没有 isGoalReached() 函数，所以删除这个声明
   */
  // bool isGoalReached() override;  // 删除这行

// 在 class MPCController 中添加以下声明

protected:
    // ===== 缺失的成员变量 =====
    std::string plugin_name_;                    // 插件名称
    double goal_tolerance_;                      // 目标距离容差
    double rotation_tolerance_;                  // 旋转角度容差
    double speed_limit_;                         // 速度限制
    bool is_percentage_;                         // 是否为百分比限制

    // ===== 缺失的辅助函数声明 =====
    std::vector<geometry_msgs::msg::PoseStamped> prune(
        const geometry_msgs::msg::PoseStamped & robot_pose);
    
    void getLookAheadPoint(
        double lookahead_dist,
        const geometry_msgs::msg::PoseStamped & robot_pose,
        const std::vector<geometry_msgs::msg::PoseStamped> & path,
        rmp::common::geometry::Point3d* lookahead_pt,
        double* kappa);
    
    double normalizeAngle(double angle);   
    
    double getYawAngle(const geometry_msgs::msg::PoseStamped& pose);
    
    template<typename T>
    T clamp(const T& value, const T& min, const T& max);

private:
  /**
   * @brief Execute MPC control process
   */
  Eigen::Vector3d _mpcControl(Eigen::Vector3d s_local,
                              const std::vector<Eigen::Vector3d>& ref_trajectory,
                              Eigen::Vector3d u_prev, Eigen::Vector3d robot_pose_global);

  // ############# MPC特定成员变量 #############

  bool initialized_ = false;                  // 初始化标志
  bool goal_reached_ = false;                 // 目标到达标志（控制器内部使用）
  bool initialized_loop_ = false;
  
  // 权重矩阵（核心MPC参数）
  Eigen::Matrix3d Q_;     // 状态误差权重
  Eigen::Matrix3d R_;     // 控制误差权重
  Eigen::Vector3d last_control_; // 上一时刻的实际控制输出: [vx, vy, w]

  // ROS2发布者（明确类型）
  // @@@@rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>::SharedPtr target_pt_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr target_pt_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr local_path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr mpc_trajectory_pub_;

  // 目标状态（用于到达判断）
  double goal_x_ = 0.0;
  double goal_y_ = 0.0;
  double goal_theta_ = 0.0;

  // MPC配置参数（直接存储为基本类型，避免Protobuf使用问题）
  double q_matrix_x_;
  double q_matrix_y_;
  double q_matrix_theta_;
  double r_matrix_v_;
  double r_matrix_v_y_;
  double r_matrix_w_;
  int predict_time_domain_;
  int control_time_domain_;
  double lookahead_time_;
  double min_lookahead_dist_;
  double max_lookahead_dist_;
  double delta_linear_velocity_min_;
  double delta_linear_velocity_max_;
  double delta_angular_velocity_min_;
  double delta_angular_velocity_max_;
  double control_dt_;
  double min_linear_velocity_;
  double max_linear_velocity_;
  double min_angular_velocity_;
  double max_angular_velocity_;

  // 新增：记录上一次最近点的索引
  size_t last_closest_index_;
  int prune_window_size_;
  double curvature_sensitivity_;
  double curvature_scan_dist_;
  double last_lookahead_dist_ = 0.5;

  double long_lookahead_dist_;
  double min_turning_vel_;
  double max_kappa_threshold_;
  double kappa_decay_rate_;
  double geo_v_factor_;
  double min_geo_v_;
  double vel_smooth_factor_;
  double sampling_v_smooth_factor_;
  double dynamic_v_offset_;
  
  double min_startup_speed_;
  double lookahead_smooth_factor_;
};


}  // namespace controller
}  // namespace rmp

#endif
