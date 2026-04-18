/**
 * *********************************************************
 *
 * @file: mpc_controller.cpp
 * @brief: MPC Controller implementation for ROS2
 * @author: Yang Haodong, Sun Chengjie
 * @date: 2024-01-31
 * @version: 2.0 (ROS2 Migration, nav2 compatible)
 *
 * Copyright (c) 2024, Yang Haodong.
 * All rights reserved.
 *
 * --------------------------------------------------------
 *
 * ********************************************************
 */

#include <osqp/osqp.h>
#include <rclcpp/time.hpp>
#include <nav2_core/exceptions.hpp>
#include <unsupported/Eigen/KroneckerProduct>
#include <unsupported/Eigen/MatrixFunctions>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "common/util/log.h"
#include "common/util/visualizer.hpp"
#include "common/math/math_helper.h"
#include "common/geometry/angles.h"
#include "mpc_controller/mpc_controller.hpp"

PLUGINLIB_EXPORT_CLASS(rmp::controller::MPCController, nav2_core::Controller)

using namespace rmp::common::math;
using namespace rmp::common::geometry;

namespace rmp {
namespace controller {

// 静态常量定义
static constexpr int X_DIM = 3;
static constexpr int U_DIM = 3;

MPCController::MPCController()
  : initialized_(false)
  , goal_reached_(false) 
  , last_control_(Eigen::Vector3d(0, 0, 0)) 
  , last_closest_index_(0) // <--- 新增初始化
  , last_lookahead_dist_(0.5)
  {
}

void MPCController::configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & parent,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros) {
  
  auto node = parent; //.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock node in MPCController::configure");
  }

  node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  logger_ = node->get_logger();
  plugin_name_ = name;

  // ROS2参数声明与获取
  node->declare_parameter<double>(name + ".q_matrix_x", 1.0);
  node->declare_parameter<double>(name + ".q_matrix_y", 1.0);
  node->declare_parameter<double>(name + ".q_matrix_theta", 1.0);
  node->declare_parameter<double>(name + ".r_matrix_v", 0.1);
  node->declare_parameter<double>(name + ".r_matrix_v_y", 0.1); 
  node->declare_parameter<double>(name + ".r_matrix_w", 0.1);
  node->declare_parameter<int>(name + ".predict_time_domain", 10);
  node->declare_parameter<int>(name + ".control_time_domain", 10);
  node->declare_parameter<double>(name + ".lookahead_time", 1.5);
  node->declare_parameter<double>(name + ".min_lookahead_dist", 0.5);
  node->declare_parameter<double>(name + ".max_lookahead_dist", 3.0);
  node->declare_parameter<double>(name + ".delta_linear_velocity_min", -0.5);
  node->declare_parameter<double>(name + ".delta_linear_velocity_max", 0.5);
  node->declare_parameter<double>(name + ".delta_angular_velocity_min", -1.0);
  node->declare_parameter<double>(name + ".delta_angular_velocity_max", 1.0);
  node->declare_parameter<double>(name + ".control_dt", 0.1);
  node->declare_parameter<double>(name + ".goal_tolerance", 0.3);
  node->declare_parameter<double>(name + ".rotation_tolerance", 0.1);
  node->declare_parameter<double>(name + ".min_linear_velocity", 0.0);
  node->declare_parameter<double>(name + ".max_linear_velocity", 5.0);
  node->declare_parameter<double>(name + ".min_angular_velocity", 0.0);
  node->declare_parameter<double>(name + ".max_angular_velocity", 5.0);
  node->declare_parameter<int>(name + ".prune_window_size", 50); // 默认50个点 (约2.5米)
  node->declare_parameter<double>(name + ".curvature_sensitivity", 2.0);
  node->declare_parameter<double>(name + ".curvature_scan_dist", 2.0);

  node->declare_parameter<double>(name + ".long_lookahead_dist", 1.3);
  node->declare_parameter<double>(name + ".min_turning_vel", 1.2);
  node->declare_parameter<double>(name + ".max_kappa_threshold", 0.6);
  node->declare_parameter<double>(name + ".kappa_decay_rate", 0.9);
  node->declare_parameter<double>(name + ".geo_v_factor", 1.5);
  node->declare_parameter<double>(name + ".min_geo_v", 0.8);
  node->declare_parameter<double>(name + ".vel_smooth_factor", 0.85);
  node->declare_parameter<double>(name + ".sampling_v_smooth_factor", 0.95);
  node->declare_parameter<double>(name + ".dynamic_v_offset", 2.5);
  node->declare_parameter<double>(name + ".min_startup_speed", 0.5);
  node->declare_parameter<double>(name + ".lookahead_smooth_factor", 0.4);


  // 获取参数
  node->get_parameter(name + ".q_matrix_x", q_matrix_x_);
  node->get_parameter(name + ".q_matrix_y", q_matrix_y_);
  node->get_parameter(name + ".q_matrix_theta", q_matrix_theta_);
  node->get_parameter(name + ".r_matrix_v", r_matrix_v_);
  node->get_parameter(name + ".r_matrix_v_y", r_matrix_v_y_);
  node->get_parameter(name + ".r_matrix_w", r_matrix_w_);
  node->get_parameter(name + ".predict_time_domain", predict_time_domain_);
  node->get_parameter(name + ".control_time_domain", control_time_domain_);
  node->get_parameter(name + ".lookahead_time", lookahead_time_);
  node->get_parameter(name + ".min_lookahead_dist", min_lookahead_dist_);
  node->get_parameter(name + ".max_lookahead_dist", max_lookahead_dist_);
  node->get_parameter(name + ".delta_linear_velocity_min", delta_linear_velocity_min_);
  node->get_parameter(name + ".delta_linear_velocity_max", delta_linear_velocity_max_);
  node->get_parameter(name + ".delta_angular_velocity_min", delta_angular_velocity_min_);
  node->get_parameter(name + ".delta_angular_velocity_max", delta_angular_velocity_max_);
  node->get_parameter(name + ".control_dt", control_dt_);
  node->get_parameter(name + ".goal_tolerance", goal_tolerance_);
  node->get_parameter(name + ".rotation_tolerance", rotation_tolerance_);
  node->get_parameter(name + ".min_linear_velocity", min_linear_velocity_);
  node->get_parameter(name + ".max_linear_velocity", max_linear_velocity_);
  node->get_parameter(name + ".min_angular_velocity", min_angular_velocity_);
  node->get_parameter(name + ".max_angular_velocity", max_angular_velocity_);
  node->get_parameter(name + ".prune_window_size", prune_window_size_);
  node->get_parameter(name + ".curvature_sensitivity", curvature_sensitivity_);
  node->get_parameter(name + ".curvature_scan_dist", curvature_scan_dist_);

  node->get_parameter(name + ".long_lookahead_dist", long_lookahead_dist_);
  node->get_parameter(name + ".min_turning_vel", min_turning_vel_);
  node->get_parameter(name + ".max_kappa_threshold", max_kappa_threshold_);
  node->get_parameter(name + ".kappa_decay_rate", kappa_decay_rate_);
  node->get_parameter(name + ".geo_v_factor", geo_v_factor_);
  node->get_parameter(name + ".min_geo_v", min_geo_v_);
  node->get_parameter(name + ".vel_smooth_factor", vel_smooth_factor_);
  node->get_parameter(name + ".sampling_v_smooth_factor", sampling_v_smooth_factor_);
  node->get_parameter(name + ".dynamic_v_offset", dynamic_v_offset_);
  node->get_parameter(name + ".min_startup_speed", min_startup_speed_);
  node->get_parameter(name + ".lookahead_smooth_factor", lookahead_smooth_factor_);


  RCLCPP_INFO(logger_, "====== MPC控制器参数配置 ======");
  RCLCPP_INFO(logger_, "权重矩阵 Q: [%.2f, %.2f, %.2f]", 
              q_matrix_x_, q_matrix_y_, q_matrix_theta_);

  RCLCPP_INFO(logger_, "权重矩阵 R: [%.3f, %.3f, %.3f]", 
              r_matrix_v_, r_matrix_v_y_, r_matrix_w_);

  RCLCPP_INFO(logger_, "预测/控制时域: %d/%d", 
              predict_time_domain_, control_time_domain_);

  RCLCPP_INFO(logger_, "前瞻距离: %.1f (min=%.1f, max=%.1f)", 
              lookahead_time_, min_lookahead_dist_, max_lookahead_dist_);

  RCLCPP_INFO(logger_, "控制增量限制: v=[%.1f, %.1f], w=[%.1f, %.1f]",
              delta_linear_velocity_min_, delta_linear_velocity_max_,
              delta_angular_velocity_min_, delta_angular_velocity_max_);

  RCLCPP_INFO(logger_, "控制周期: %.2fs", control_dt_);

  RCLCPP_INFO(logger_, "容差: 位置=%.2f, 角度=%.2f", 
              goal_tolerance_, rotation_tolerance_);

  RCLCPP_INFO(logger_, "Prune Search Window: %d points", prune_window_size_);
              
  RCLCPP_INFO(logger_, "=================================");

  // 初始化矩阵
  Q_ = Eigen::Matrix3d::Zero();
  Q_(0, 0) = q_matrix_x_;
  Q_(1, 1) = q_matrix_y_;
  Q_(2, 2) = q_matrix_theta_;

  R_ = Eigen::Matrix3d::Zero();
  R_(0, 0) = r_matrix_v_;
  R_(1, 1) = r_matrix_v_y_;
  R_(2, 2) = r_matrix_w_;

  // 创建ROS2发布者
  target_pt_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      name + "/target_point", 10);
  current_pose_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
      name + "/current_pose", 10);
  local_path_pub_ = node->create_publisher<nav_msgs::msg::Path>(
      name + "/local_plan", 10);
  mpc_trajectory_pub_ = node->create_publisher<nav_msgs::msg::Path>(
      name + "/mpc_trajectory", 10);

  // 初始控制增量
  last_control_ = Eigen::Vector3d(0, 0, 0);

  initialized_ = true;
  RCLCPP_INFO(logger_, "MPC Controller configured successfully!");
}

void MPCController::cleanup() {
  local_path_pub_.reset();
  target_pt_pub_.reset();
  current_pose_pub_.reset();
  mpc_trajectory_pub_.reset();
  global_plan_.clear();
  initialized_ = false;
  RCLCPP_INFO(logger_, "MPC Controller cleaned up");
}

void MPCController::activate() {
  if (local_path_pub_) {
    local_path_pub_->on_activate();
  }
  if (target_pt_pub_) target_pt_pub_->on_activate();
  if (current_pose_pub_) current_pose_pub_->on_activate();
  if (mpc_trajectory_pub_) mpc_trajectory_pub_->on_activate();
  RCLCPP_INFO(logger_, "MPC Controller activated");
}

void MPCController::deactivate() {
  if (local_path_pub_) {
    local_path_pub_->on_deactivate();
  }
  if (target_pt_pub_) target_pt_pub_->on_deactivate();
  if (current_pose_pub_) current_pose_pub_->on_deactivate();
  if (mpc_trajectory_pub_) mpc_trajectory_pub_->on_deactivate();
  RCLCPP_INFO(logger_, "MPC Controller deactivated");
}

void MPCController::setPlan(const nav_msgs::msg::Path & path) {
  if (!initialized_) {
    RCLCPP_ERROR(logger_, "This planner has not been configured, please call configure() before using this planner");
    throw nav2_core::PlannerException("MPC Controller not configured");
  }

  RCLCPP_INFO(logger_, "Got new plan with %zu poses", path.poses.size());

  // 设置新路径
  global_plan_.clear();
  global_plan_ = path.poses;
  last_closest_index_ = 0; // <--- 新增：重置索引

  // 重置目标参数
  if (!global_plan_.empty()) {
    auto& goal_pose = global_plan_.back();
    if (goal_x_ != goal_pose.pose.position.x ||
        goal_y_ != goal_pose.pose.position.y) {
      goal_x_ = goal_pose.pose.position.x;
      goal_y_ = goal_pose.pose.position.y;
      goal_theta_ = getYawAngle(goal_pose);
      goal_reached_ = false;
      RCLCPP_INFO(logger_, "Goal updated to (%.2f, %.2f, %.2f)", 
                  goal_x_, goal_y_, goal_theta_);
    }
  }
}

// void MPCController::setSpeedLimit(const double & speed_limit, const bool & percentage) {
//   RCLCPP_INFO(logger_, "Setting speed limit: %.2f (percentage: %s)", 
//               speed_limit, percentage ? "true" : "false");
//   // 可根据需要实现速度限制逻辑
//   speed_limit_ = speed_limit;
//   is_percentage_ = percentage;
 //}

geometry_msgs::msg::TwistStamped MPCController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity/*,
    nav2_core::GoalChecker * goal_checker */) {
  
  if (!initialized_) {
    RCLCPP_ERROR(logger_, "MPC Controller has not been configured");
    throw nav2_core::PlannerException("MPC Controller not configured");
  }

  auto node = node_.lock();
  if (!node) {
    throw nav2_core::PlannerException("Node not available");
  }

  auto now = node->now();

  // 获取机器人位姿
  geometry_msgs::msg::PoseStamped robot_pose_map;
  if (!costmap_ros_->getRobotPose(robot_pose_map)) {
    RCLCPP_ERROR(logger_, "Failed to get robot pose from costmap");
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.stamp = now;
    cmd_vel.header.frame_id = "base_footprint";
    cmd_vel.twist.linear.x = 0.0;
    cmd_vel.twist.linear.y = 0.0;
    cmd_vel.twist.angular.z = 0.0;
    return cmd_vel;
  }

  // 获取速度
  double vx_local = velocity.linear.x;
  double vy_local = velocity.linear.y;

  // 路径裁剪
  std::vector<geometry_msgs::msg::PoseStamped> prune_plan = prune(robot_pose_map);

  // ========== 1. 首先发布局部路径（即使为空） ==========
  if (local_path_pub_) {
  nav_msgs::msg::Path local_path;
  local_path.header.frame_id = "map";
  local_path.header.stamp = now;
  const double VISUALIZATION_DIST = 4.0;
  
  // 只添加局部代价地图范围内的路径点
  for (const auto& pose : prune_plan) {
    // 检查该点是否在局部代价地图内
    //int mx, my;
    //if (worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
      // 检查是否在局部代价地图的有效范围内
      // 这里假设局部代价地图是正方形，半径为 local_costmap_size/2
      // double map_size_x = costmap_ros_->getCostmap()->getSizeInMetersX();
      // double local_costmap_radius = map_size_x / 2.0;
      double dx = pose.pose.position.x - robot_pose_map.pose.position.x;
      double dy = pose.pose.position.y - robot_pose_map.pose.position.y;
      double distance = std::hypot(dx, dy);
      
      if (distance <= VISUALIZATION_DIST ) { //local_costmap_radius
        local_path.poses.push_back(pose);
      } else {
        break;
    }
  }
  
  // 如果局部路径为空，至少添加机器人当前位置
  if (local_path.poses.empty()) {
    geometry_msgs::msg::PoseStamped robot_pose_start = robot_pose_map;
    robot_pose_start.header = local_path.header;
    local_path.poses.push_back(robot_pose_start);
  }
  
  local_path_pub_->publish(local_path);
  }

  // ========== 2. 检查裁剪后的路径 ==========
  RCLCPP_DEBUG(logger_, "Pruned plan size: %zu", prune_plan.size());
  if (!prune_plan.empty()) {
    RCLCPP_DEBUG(logger_, "First point: (%.2f, %.2f)", 
                 prune_plan[0].pose.position.x,
                 prune_plan[0].pose.position.y);
    RCLCPP_DEBUG(logger_, "Last point: (%.2f, %.2f)", 
                 prune_plan.back().pose.position.x,
                 prune_plan.back().pose.position.y);
  } else {
    RCLCPP_WARN(logger_, "Pruned plan is empty, cannot compute velocity commands");
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.stamp = now;
    cmd_vel.header.frame_id = "base_footprint";
    cmd_vel.twist.linear.x = 0.0;
    cmd_vel.twist.linear.y = 0.0;
    cmd_vel.twist.angular.z = 0.0;
    return cmd_vel;
  }

  // ========== 3. 正常MPC控制流程 ==========
  // 计算前瞻距离
  // ========== 修复前瞻距离计算 (打破死锁) ==========
  // 1. 获取当前测量速度 (可能因为里程计滞后而很小)
  double current_speed = std::hypot(vx_local, vy_local);

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.stamp = now;
  cmd_vel.header.frame_id = "base_footprint";

  // 获取上一时刻的指令速度 (MPC想要达到的速度)
  // last_control_ 存的是 [vx, vy, w]，我们取线速度模长
  double cmd_speed = last_control_.head(2).norm();

  // 核心修复：取两者的最大值
  // 逻辑：如果我要跑 2m/s，哪怕现在显示是 0，我也要往 2m/s 对应的地方看！
  double speed_for_lookahead = std::max(current_speed, cmd_speed);

  // 给一个最小启动速度 (比如 0.5)，防止静止起步时看脚底下
  speed_for_lookahead = std::max(speed_for_lookahead, min_startup_speed_);

  // 2. 计算前瞻距离 (Simplified Logic to fix Cut-Corner)
  // 核心策略：固定前瞻时间（比如 0.8秒），让物理规律起作用，速度越快看越远，但受限。
  // 0.8秒是一个经验值，适合大多数室内机器人
  double L_calculated = speed_for_lookahead * lookahead_time_;

  // 3. 严格截断 (防切弯的关键！)
  // 这里的 min 和 max 非常重要。
  // 建议在参数服务器(yaml)里把 max_lookahead_dist 设为 0.8 或 1.0，绝不要超过 1.0
  double L = clamp(L_calculated, min_lookahead_dist_, max_lookahead_dist_);

  // 4. 平滑滤波 (防止 L 突变导致舵机/电机抖动)
  // 0.6 是历史权重，0.4 是当前权重
  last_lookahead_dist_ = (1.0 - lookahead_smooth_factor_) * last_lookahead_dist_ + lookahead_smooth_factor_ * L;
  L = last_lookahead_dist_;

  // 修复后的日志打印 (去掉了不存在的变量)
  RCLCPP_INFO_THROTTLE(logger_, *node->get_clock(), 500, 
      "MPC Lookahead: Speed=%.2f, Raw_L=%.2f, Final_L=%.2f (Min=%.2f, Max=%.2f)", 
      speed_for_lookahead, L_calculated, L, min_lookahead_dist_, max_lookahead_dist_);

  // --------------------------------------------------------
  // 🚀 轨迹采样与坐标转换 (Trajectory Sampling)
  // --------------------------------------------------------
    
  // 1. 确定参考速度 (依然保留你的弯道减速逻辑，这很好！)
  // 先算一个大概的 Lookahead 用于计算曲率
  // double lookahead_dist_for_kappa = std::max(current_speed * 1.0, 0.5); // 原来的代码
  
  // 🔥🔥🔥 核心修改：双前瞻扫描 (Dual Scan) 🔥🔥🔥
  // 扫描 1 (近处)：保证贴线精度
  double kappa_short;
  Point3d pt_short;
  getLookAheadPoint(L, robot_pose_map, prune_plan, &pt_short, &kappa_short);

  // 扫描 2 (远处)：提前预警弯道，解决入弯凸起！
  // 强制看 1.5 米远 (或者 max_vel * 0.8s)
  double kappa_long;
  Point3d pt_long; // 这个点只用来算曲率，不走它
  getLookAheadPoint(long_lookahead_dist_, robot_pose_map, prune_plan, &pt_long, &kappa_long);

  Point3d lookahead_pt = pt_short;

// ==================== 修改开始 (Fix: 平滑速度 & 解耦采样) ====================

  // 1. 原始曲率获取 (看近处和远处的最大值)
  double raw_kappa = std::max(std::abs(kappa_short), std::abs(kappa_long));

  // 🔥 新增：老司机曲率记忆滤波器 (Fast Attack, Slow Decay) 🔥
  // 专门解决“弯道中反复伸缩”和“出弯过早加速”的问题
  static double smoothed_kappa = 0.0;
  
  if (raw_kappa > smoothed_kappa) {
      // 进弯策略：只要看到大弯，立刻拉高警报 (瞬间响应)
      smoothed_kappa = raw_kappa; 
  } else {
      // 出弯策略：前面已经是直道了，但脑子里的警报要慢慢解除
      // 0.95 的衰减率，意味着大约需要 1.5 ~ 2.0 秒才会彻底忘掉弯道
      // 这正好是车身物理驶出弯道所需的时间！
      smoothed_kappa = kappa_decay_rate_ * smoothed_kappa 
                     + (1.0 - kappa_decay_rate_) * raw_kappa;
  }

  // 后续的所有逻辑，全部基于这个带有记忆的“平滑曲率”
  double temp_kappa = smoothed_kappa;

  // 1. 计算原始目标速度 (Raw Target Velocity)
  double raw_target_v = max_linear_velocity_;
  // 🔥 修改A：放宽弯道限速阈值
  // 以前 > 0.4 就开始减速，现在允许 > 0.6 才减速，麦轮过弯能力很强的！
  if (temp_kappa > max_kappa_threshold_) {
      // 归一化比例，曲率 0.6~1.2 之间线性插值
      double ratio = std::clamp((temp_kappa - max_kappa_threshold_) / max_kappa_threshold_, 0.0, 1.0);
      
      // 🔥 修改B：提高过弯最低速度
      // 以前最低降到 0.5，太慢了！现在最低只降到 1.2 m/s (哨兵底盘稳得很)
      // 如果发现过弯甩尾严重，可以把这个 1.2 稍微改小到 1.0
      raw_target_v = (1.0 - ratio) * max_linear_velocity_ + ratio * min_turning_vel_;
  }
  // 2. 🔥 修复核心1：速度平滑滤波 (解决绿线抽搐)
  // 使用静态变量记录上一帧的规划速度，防止因为 kappa 突变导致速度剧烈跳变
  // 注意：这相当于给规划层加了一个低通滤波器
  static double smooth_target_v = 0.0;
  // 0.9 是历史权重(惯性)，0.1 是当前权重。数值越大越平滑，反应越慢。
  // 这里的平滑是为了让蓝点（参考轨迹）不要像手风琴一样伸缩。
  smooth_target_v = vel_smooth_factor_ * smooth_target_v + (1.0 - vel_smooth_factor_) * raw_target_v;

  std::vector<Eigen::Vector3d> ref_trajectory;
  double dt = control_dt_;
  double robot_yaw = tf2::getYaw(robot_pose_map.pose.orientation);
  double cos_th = cos(robot_yaw);
  double sin_th = sin(robot_yaw);

  // 在 prune_plan 上进行距离搜索
  size_t curr_idx = 0; // 从剪枝后的路径起点开始
  double dist_on_path = 0.0;

  // 4. 采样速度修正 (核心修正点)
  double current_phys_speed = std::hypot(vx_local, vy_local);

  // (A) 物理速度基础
  // 绿线长度 = 采样速度 * 预测时间(1.0s)
  // 基础逻辑：在当前物理速度基础上，多看 2.5m 的距离，保证直道视野足够长
  double dynamic_v = current_phys_speed + dynamic_v_offset_;

  // (B) 几何曲率约束 (核心：过弯必须短！)
  // 这里的逻辑决定了“过弯时不切弯”
  double geo_v = max_linear_velocity_;
  
  // 只有当曲率明显时才限制
  if (temp_kappa > 0.05) {
      // 公式的意思是：如果弯道半径是 R (1/kappa)，我看出去的距离不要超过 1.5 * R
      // 系数 1.5 是经验值：既能贴合弯道，又不会缩得太短看不见
      geo_v = 1.7 / std::abs(temp_kappa);
  }
  
  // 给一个保底值(0.8m)，防止在极急的弯道绿线缩成一个点，太难看
  geo_v = std::max(geo_v, min_geo_v_);

  // (C) 竞价机制：谁小听谁的
  // 直线时：kappa小 -> geo_v 极大 -> 采纳 dynamic_v (长)
  // 弯道时：kappa大 -> geo_v 极小 -> 采纳 geo_v (短)
  double raw_sampling_v = std::min({smooth_target_v, dynamic_v, geo_v});
  
  // 设定绝对上下限
  raw_sampling_v = std::clamp(raw_sampling_v, 0.5, max_linear_velocity_);

  // (D) 🔥 核心：对称低通滤波 (Symmetric Low-Pass Filter) 🔥
  // 解决“抽搐”的终极方案。
  // 静态变量记录上一帧的最终长度（速度）
  static double final_sampling_v = 0.5;

  // 0.9 是惯性系数 (0.0~1.0)。
  // 0.9 = 非常平滑，变化慢（像大船），能彻底过滤掉所有高频抽搐
  // 这里的 0.1 代表每次只接受 10% 的新变化，让绿线像呼吸一样平稳
  final_sampling_v = sampling_v_smooth_factor_ * final_sampling_v
                   + (1.0 - sampling_v_smooth_factor_) * raw_sampling_v;

  // 赋值给最终使用的变量
  double sampling_v = final_sampling_v;
  
  // ==================== 修改结束 ====================

  // 遍历预测时域 (比如 N=10)
  for (int k = 1; k <= predict_time_domain_; ++k) {
      // 第 k 步的期望距离: 速度 * 时间
      double target_dist = k * dt * sampling_v;
      
      // 在路径上向前搜索，直到累计距离达到 target_dist
      while (curr_idx < prune_plan.size() - 1) {
          double seg_dist = std::hypot(
              prune_plan[curr_idx+1].pose.position.x - prune_plan[curr_idx].pose.position.x,
              prune_plan[curr_idx+1].pose.position.y - prune_plan[curr_idx].pose.position.y
          );
          
          if (dist_on_path + seg_dist > target_dist) {
              break; // 找到了，就在这两点之间
          }
          
          dist_on_path += seg_dist;
          curr_idx++;
      }
      
      // 获取目标点的全局坐标 (简单的最近点，不做插值也够用了，因为dt很小)
      // 如果想要更平滑，可以用线性插值，但这里直接取 idx+1 也可以
      size_t target_idx = std::min(curr_idx + 1, prune_plan.size() - 1);
      geometry_msgs::msg::PoseStamped target_pose = prune_plan[target_idx];      

      // 🔥🔥🔥 核心：全局坐标 -> 局部坐标转换 🔥🔥🔥
      double dx_global = target_pose.pose.position.x - robot_pose_map.pose.position.x;
      double dy_global = target_pose.pose.position.y - robot_pose_map.pose.position.y;

      // 旋转矩阵 R^T * dP (这一步是小车能走直线的关键)
      double dx_local = dx_global * cos_th + dy_global * sin_th;
      double dy_local = -dx_global * sin_th + dy_global * cos_th;

      // 存入轨迹向量
      ref_trajectory.push_back(Eigen::Vector3d(dx_local, dy_local, 0.0));
  }

  // 3. 构建其他 MPC 输入
  Eigen::Vector3d s_local(0, 0, 0); // 当前状态 (Local Frame), 这里的 0 代表“当前位置误差为0”

  Eigen::Vector3d robot_pose_global(robot_pose_map.pose.position.x, 
                                    robot_pose_map.pose.position.y, 
                                    robot_yaw); 
  
  // 4. 热启动：直接用上一时刻的局部速度 (不需要转全局！)
  Eigen::Vector3d u_prev_local = last_control_; 

  // 5. 调用 MPC 求解 (传入局部变量)
  // robot_pose_global 仅用于生成绿线
  Eigen::Vector3d robot_pose_global_vec(robot_pose_map.pose.position.x, robot_pose_map.pose.position.y, robot_yaw);
  Eigen::Vector3d u_local = _mpcControl(s_local, ref_trajectory, u_prev_local, robot_pose_global_vec);

  // 6. 直接赋值 (MPC算出的就是车身速度，不需要再转了)
  double v_body_x = u_local[0];
  double v_body_y = u_local[1];

  // 4. 赋值给 cmd_vel
  // 这里的 linear.x 和 y 就是真正的麦轮解算输入了
  cmd_vel.twist.linear.x = clamp(v_body_x, min_linear_velocity_, max_linear_velocity_);
  cmd_vel.twist.linear.y = clamp(v_body_y, min_linear_velocity_, max_linear_velocity_);
  
  // 5. 处理角速度 (响应你的第二个问题)
  // 既然小陀螺自旋不归 MPC 管，那 MPC 这里就应该“闭嘴”，发 0 即可。
  // 底层控制板会叠加自旋速度，或者你在其他节点发自旋指令。
  cmd_vel.twist.angular.z = 0.0; 

  // (可选) 如果你希望 MPC 能够控制车头对准路径方向（非小陀螺模式），可以用下面这行：
  // cmd_vel.twist.angular.z = clamp(u_global[2], -max_angular_velocity_, max_angular_velocity_);

  // 更新调试信息
  last_control_ = Eigen::Vector3d(v_body_x, v_body_y, 0.0);
  
  RCLCPP_DEBUG(logger_, "Global MPC: BodyV=(%.2f, %.2f), Yaw=%.2f",
                v_body_x, v_body_y, robot_yaw);

  // 发布机器人位姿 (调试用)
  current_pose_pub_->publish(robot_pose_map);

    // RCLCPP_INFO(logger_, "🔥 最终速度命令: vx=%.4f, vy=%.4f, w=%.4f", 
    //         cmd_vel.twist.linear.x, cmd_vel.twist.linear.y, cmd_vel.twist.angular.z);
            
  // nav2兼容性：使用GoalChecker检查是否到达目标
  // if (goal_checker && !goal_reached_) {
  //   geometry_msgs::msg::PoseStamped robot_pose_stamped;
  //   robot_pose_stamped.header = robot_pose_map.header;
  //   robot_pose_stamped.pose = robot_pose_map.pose;
    
  //   geometry_msgs::msg::PoseStamped goal_pose_stamped;
  //   goal_pose_stamped.header = global_plan_.back().header;
  //   goal_pose_stamped.pose.position.x = goal_x_;
  //   goal_pose_stamped.pose.position.y = goal_y_;
  //   goal_pose_stamped.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), goal_theta_));
    
  //   if (goal_checker->isGoalReached(robot_pose_stamped.pose, goal_pose_stamped.pose, velocity)) {
  //     goal_reached_ = true;GoalC
  //     cmd_vel.twist.linear.x = 0.0;
  //     cmd_vel.twist.linear.y = 0.0;
  //     cmd_vel.twist.angular.z = 0.0;
  //     RCLCPP_INFO(logger_, "Goal reached according to nav2 GoalChecker");
    //}
  //}
      
// ==================== 可视化逻辑 (MarkerArray 打包版) ====================
  // 只有当有人订阅时才计算，节省算力
  if (target_pt_pub_->get_subscription_count() > 0) {
      
      visualization_msgs::msg::MarkerArray marker_array;
      rclcpp::Time current_time = rclcpp::Time(0); // 只要最新

      // ----------------- 1. 红球 (近处 Lookahead) -----------------
      visualization_msgs::msg::Marker red_marker;
      red_marker.header.frame_id = "map";
      red_marker.header.stamp = current_time;
      red_marker.ns = "debug_lookahead";
      red_marker.id = 0;
      red_marker.type = visualization_msgs::msg::Marker::SPHERE;
      red_marker.action = visualization_msgs::msg::Marker::ADD;
      red_marker.pose.position.x = lookahead_pt.x();
      red_marker.pose.position.y = lookahead_pt.y();
      red_marker.pose.position.z = 0.1;
      red_marker.scale.x = 0.3; red_marker.scale.y = 0.3; red_marker.scale.z = 0.3;
      red_marker.color.r = 1.0; red_marker.color.g = 0.0; red_marker.color.b = 0.0; red_marker.color.a = 0.8;
      red_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
      
      marker_array.markers.push_back(red_marker);

      // ----------------- 2. 黄星 (远处 侦查点) -----------------
      visualization_msgs::msg::Marker yellow_marker;
      yellow_marker.header.frame_id = "map";
      yellow_marker.header.stamp = current_time;
      yellow_marker.ns = "debug_far_lookahead";
      yellow_marker.id = 1; // 这里的 ID 必须不同
      yellow_marker.type = visualization_msgs::msg::Marker::SPHERE;
      yellow_marker.action = visualization_msgs::msg::Marker::ADD;
      yellow_marker.pose.position.x = pt_long.x();
      yellow_marker.pose.position.y = pt_long.y();
      yellow_marker.pose.position.z = 0.5;
      yellow_marker.scale.x = 0.2; yellow_marker.scale.y = 0.2; yellow_marker.scale.z = 0.2;
      yellow_marker.color.r = 1.0; yellow_marker.color.g = 1.0; yellow_marker.color.b = 0.0; yellow_marker.color.a = 0.8;
      yellow_marker.lifetime = rclcpp::Duration::from_seconds(0.2);

      marker_array.markers.push_back(yellow_marker);

      // ----------------- 3. 蓝点阵 (参考轨迹) -----------------
      visualization_msgs::msg::Marker traj_marker;
      traj_marker.header.frame_id = "map";
      traj_marker.header.stamp = current_time;
      traj_marker.ns = "debug_ref_traj";
      traj_marker.id = 2; // ID 必须不同
      traj_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      traj_marker.action = visualization_msgs::msg::Marker::ADD;
      traj_marker.scale.x = 0.1; traj_marker.scale.y = 0.1; traj_marker.scale.z = 0.1;
      traj_marker.color.r = 0.0; traj_marker.color.g = 0.0; traj_marker.color.b = 1.0; traj_marker.color.a = 0.8;
      traj_marker.lifetime = rclcpp::Duration::from_seconds(0.2);

      // 计算局部坐标到全局地图坐标的旋转矩阵
      double robot_yaw = tf2::getYaw(robot_pose_map.pose.orientation);
      double cos_yaw = cos(robot_yaw);
      double sin_yaw = sin(robot_yaw);

      for(const auto& pt : ref_trajectory) {
          geometry_msgs::msg::Point p;
          
          // pt 是局部坐标 [x_local, y_local, 0]
          // 必须旋转才能对齐全局地图！
          double dx_global = pt[0] * cos_yaw - pt[1] * sin_yaw;
          double dy_global = pt[0] * sin_yaw + pt[1] * cos_yaw;

          p.x = robot_pose_map.pose.position.x + dx_global; 
          p.y = robot_pose_map.pose.position.y + dy_global; 
          p.z = 0.2;         
          
          traj_marker.points.push_back(p);
      }
      
      marker_array.markers.push_back(traj_marker);

      // 🔥 一次性全部发送，绝不闪烁！
      target_pt_pub_->publish(marker_array);
  }
  // 发布机器人位姿
  current_pose_pub_->publish(robot_pose_map);

  RCLCPP_INFO_THROTTLE(logger_, *node->get_clock(), 500, "🚀 MPC最终输出: vx=%.3f, vy=%.3f,w=%.3f", 
              cmd_vel.twist.linear.x, cmd_vel.twist.linear.y, cmd_vel.twist.angular.z);
              
  return cmd_vel;
}

// ===================== MPC核心算法（完全保持原作者逻辑）=====================
Eigen::Vector3d MPCController::_mpcControl(Eigen::Vector3d s_local,
                                           const std::vector<Eigen::Vector3d>& ref_trajectory,
                                           Eigen::Vector3d u_prev, Eigen::Vector3d robot_pose_global) {

  // RCLCPP_INFO(logger_, "🔥 MPC输入: s=[%.3f,%.3f,%.3f], s_d=[%.3f,%.3f,%.3f]", 
  //           s[0], s[1], s[2], s_d[0], s_d[1], s_d[2]);
  // RCLCPP_INFO(logger_, "🔥 参考输入: u_r=[%.3f,%.3f,%.3f]", u_r[0], u_r[1], u_r[2]);
  //RCLCPP_INFO(logger_, "🔥 上次控制: u_prev=[%.3f,%.3f,%.3f]", u_prev[0], u_prev[1], u_prev[2]);
  // RCLCPP_INFO(logger_, "==========================================");
  //RCLCPP_INFO(logger_, "🔥 MPC参数:");
  //RCLCPP_INFO(logger_, "  预测时域: %d步 * %.3fs = %.3fs", 
              // predict_time_domain_, control_dt_, predict_time_domain_ * control_dt_);
  // RCLCPP_INFO(logger_, "  控制时域: %d步", control_time_domain_);
  // RCLCPP_INFO(logger_, "  Q矩阵对角线: [%.2f, %.2f, %.2f]", Q_(0,0), Q_(1,1), Q_(2,2));
  // RCLCPP_INFO(logger_, "  R矩阵对角线: [%.2f, %.2f, %.2f]", R_(0,0), R_(1,1), R_(2,2));

  // RCLCPP_INFO(logger_, "🔥 状态误差:");
  
  // --------------------------------------------------------
  // 1. 计算状态误差 (State Error)
  // --------------------------------------------------------  
  // 注意：都在局部坐标系下运算
  // s_local 通常是 [0, 0, 0]
  // s_d_local 是那个被我们拉长的虚拟目标点 [dist_virtual, 0, dtheta]
  // Eigen::Vector3d err = s_local - s_d_local;
  // err[2] = normalizeAngle(err[2]);

  // RCLCPP_INFO(logger_, "  pos_err: [%.3f, %.3f], ang_err: %.3f rad", 
  //             err[0], err[1], err[2]);
  
  // 状态向量 (6 x 1) (包含状态误差和上一时刻控制量)
  Eigen::VectorXd x = Eigen::VectorXd(X_DIM + U_DIM);
  x.topLeftCorner(X_DIM, 1) = s_local;
  x.bottomLeftCorner(U_DIM, 1) = u_prev;

  // 原始状态矩阵
  Eigen::Matrix3d A_o = Eigen::Matrix3d::Identity();
  // A_o(0, 2) = -u_r[0] * sin(s_d[2]) * control_dt_;
  // A_o(1, 2) = u_r[0] * cos(s_d[2]) * control_dt_;

  // 原始控制矩阵：将局部控制转换为全局运动
  Eigen::MatrixXd B_o = Eigen::MatrixXd::Zero(X_DIM, U_DIM);
  B_o(0, 0) = control_dt_;
  B_o(1, 1) = control_dt_;
  B_o(2, 2) = control_dt_;

  // 状态矩阵 (6 x 6)
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(X_DIM + U_DIM, X_DIM + U_DIM);
  A.topLeftCorner(X_DIM, X_DIM) = A_o;
  A.topRightCorner(X_DIM, U_DIM) = B_o;
  A.bottomLeftCorner(U_DIM, X_DIM) = Eigen::MatrixXd::Zero(U_DIM, X_DIM);
  A.bottomRightCorner(U_DIM, U_DIM) = Eigen::Matrix3d::Identity();

  // 控制矩阵 (6 x 3)
  Eigen::MatrixXd B = Eigen::MatrixXd::Zero(X_DIM + U_DIM, U_DIM);
  B.topLeftCorner(X_DIM, U_DIM) = B_o;
  B.bottomLeftCorner(U_DIM, U_DIM) = Eigen::Matrix3d::Identity();

  // 输出矩阵 (3 x 6)
  Eigen::MatrixXd C = Eigen::MatrixXd::Zero(X_DIM, X_DIM + U_DIM);
  C.topLeftCorner(X_DIM, X_DIM) = Eigen::Matrix3d::Identity();
  C.topRightCorner(X_DIM, U_DIM) = Eigen::MatrixXd::Zero(X_DIM, U_DIM);

  // MPC状态矩阵
  Eigen::MatrixPower<Eigen::MatrixXd> A_pow(A);
  Eigen::MatrixXd S_x = Eigen::MatrixXd::Zero(
      X_DIM * predict_time_domain_, X_DIM + U_DIM);
  for (int i = 0; i < predict_time_domain_; i++) {
    S_x.middleRows(X_DIM * i, X_DIM) = C * A_pow(i + 1);
  }

  // MPC控制矩阵
  Eigen::MatrixXd S_u = Eigen::MatrixXd::Zero(
      X_DIM * predict_time_domain_,
      U_DIM * control_time_domain_);
  for (int i = 0; i < predict_time_domain_; i++) {
    for (int j = 0; j < control_time_domain_; j++) {
      if (j <= i) {
        S_u.block(X_DIM * i, U_DIM * j, X_DIM, U_DIM) = C * A_pow(i - j) * B;
      } else {
        S_u.block(X_DIM * i, U_DIM * j, X_DIM, U_DIM) = Eigen::MatrixXd::Zero(X_DIM, U_DIM);
      }
    }
  }

  // 优化问题
  Eigen::VectorXd Yr = Eigen::VectorXd::Zero(X_DIM * predict_time_domain_);
  for (int i = 0; i < predict_time_domain_; ++i) {
      // 安全检查：防止越界 (虽然外面会保证传够点，但为了稳健)
      int idx = std::min(i, (int)ref_trajectory.size() - 1);
      
      // 填入第 i 步的期望局部坐标 [x_ref, y_ref, theta_ref]
      Yr(i * X_DIM + 0) = ref_trajectory[idx][0];
      Yr(i * X_DIM + 1) = ref_trajectory[idx][1];
      Yr(i * X_DIM + 2) = ref_trajectory[idx][2]; // 角度已经在外面归一化了
  }

  Eigen::MatrixXd Q = Eigen::kroneckerProduct(
      Eigen::MatrixXd::Identity(predict_time_domain_,
                                predict_time_domain_),
      Q_);

  Eigen::MatrixXd R = Eigen::kroneckerProduct(
      Eigen::MatrixXd::Identity(control_time_domain_,
                                control_time_domain_),
      R_);

  Eigen::MatrixXd P = S_u.transpose() * Q * S_u + R;
  Eigen::VectorXd q = S_u.transpose() * Q * (S_x * x - Yr);

  // 边界约束（与ROS1版本完全一致）
  Eigen::Vector3d u_min(min_linear_velocity_, 
                        min_linear_velocity_,    // v_y_min
                        min_angular_velocity_);  // 最小线速度和角速度

  Eigen::Vector3d u_max(max_linear_velocity_,
                        max_linear_velocity_,    // v_y_max
                        max_angular_velocity_);  // 最大线速度和角速度

  Eigen::Vector3d du_min(delta_linear_velocity_min_,
                         delta_linear_velocity_min_,   // delta_v_y_min
                         delta_angular_velocity_min_);

  Eigen::Vector3d du_max(delta_linear_velocity_max_,
                         delta_linear_velocity_max_,  // delta_v_y_max
                         delta_angular_velocity_max_);

  Eigen::VectorXd U_min = Eigen::kroneckerProduct(
      Eigen::VectorXd::Ones(control_time_domain_), u_min);

  Eigen::VectorXd U_max = Eigen::kroneckerProduct(
      Eigen::VectorXd::Ones(control_time_domain_), u_max);

  Eigen::VectorXd U_r = Eigen::VectorXd::Zero(U_DIM * control_time_domain_);

  Eigen::VectorXd U_k_1 = Eigen::kroneckerProduct(
      Eigen::VectorXd::Ones(control_time_domain_), u_prev);

  Eigen::VectorXd dU_min = Eigen::kroneckerProduct(
      Eigen::VectorXd::Ones(control_time_domain_), du_min);

  Eigen::VectorXd dU_max = Eigen::kroneckerProduct(
      Eigen::VectorXd::Ones(control_time_domain_), du_max);

  // 约束
  Eigen::VectorXd lower = Eigen::VectorXd::Zero(2 * U_DIM * control_time_domain_);
  Eigen::VectorXd upper = Eigen::VectorXd::Zero(2 * U_DIM * control_time_domain_);

  lower.topRows(U_DIM * control_time_domain_) = U_min - U_k_1; //- U_r;
  lower.bottomRows(U_DIM * control_time_domain_) = dU_min;
  upper.topRows(U_DIM * control_time_domain_) = U_max - U_k_1; //- U_r;
  upper.bottomRows(U_DIM * control_time_domain_) = dU_max;

  // ===================== OSQP 0.6.3 API求解（与ROS1版本完全一致）=====================
  Eigen::Vector3d u = Eigen::Vector3d::Zero();
  
  // 构建P矩阵数据（CSC格式）
  std::vector<c_float> P_data;
  std::vector<c_int> P_indices;
  std::vector<c_int> P_indptr;
  int ind_P = 0;
  
  for (int col = 0; col < U_DIM * control_time_domain_; ++col) {
    P_indptr.push_back(ind_P);
    for (int row = 0; row <= col; ++row) {
      P_data.push_back(P(row, col));
      P_indices.push_back(row);
      ind_P++;
    }
  }
  P_indptr.push_back(ind_P);

  // 构建A矩阵数据（CSC格式）
  std::vector<c_float> A_data;
  std::vector<c_int> A_indices;
  std::vector<c_int> A_indptr;
  int ind_A = 0;
  A_indptr.push_back(ind_A);
  
  for (int j = 0; j < control_time_domain_; ++j) {
    for (int n = 0; n < U_DIM; ++n) {
      for (int row = U_DIM * j + n; row < U_DIM * control_time_domain_; row += U_DIM) {
        A_data.push_back(1.0);
        A_indices.push_back(row);
        ++ind_A;
      }
      A_data.push_back(1.0);
      A_indices.push_back(U_DIM * control_time_domain_ + U_DIM * j + n);
      ++ind_A;
      A_indptr.push_back(ind_A);
    }
  }

  // 构建q向量数据
  std::vector<c_float> q_data;
  for (int row = 0; row < U_DIM * control_time_domain_; ++row) {
    q_data.push_back(q(row, 0));
  }

  // 构建边界数据
  std::vector<c_float> lower_bounds;
  std::vector<c_float> upper_bounds;
  for (int row = 0; row < 2 * U_DIM * control_time_domain_; row++) {
    lower_bounds.push_back(lower(row, 0));
    upper_bounds.push_back(upper(row, 0));
  }

  // 创建OSQP数据（使用与ROS1版本相同的旧API）
  OSQPData* data = (OSQPData*)c_malloc(sizeof(OSQPData));
  OSQPSettings* settings = (OSQPSettings*)c_malloc(sizeof(OSQPSettings));
  OSQPWorkspace* work = nullptr;
  
  if (!data || !settings) {
    RCLCPP_ERROR(logger_, "Failed to allocate OSQP data structures");
    if (data) c_free(data);
    if (settings) c_free(settings);
    return u;
  }

  // 初始化设置（与ROS1版本相同）
  osqp_set_default_settings(settings);
  settings->verbose = false;
  settings->warm_start = true;
  settings->max_iter = 4000;
  settings->eps_abs = 1e-5;
  settings->eps_rel = 1e-5;

  // 填充数据
  data->n = U_DIM * control_time_domain_;
  data->m = 2 * U_DIM * control_time_domain_;
  data->P = csc_matrix(data->n, data->n, P_data.size(), P_data.data(), 
                       P_indices.data(), P_indptr.data());
  data->q = q_data.data();
  data->A = csc_matrix(data->m, data->n, A_data.size(), A_data.data(), 
                       A_indices.data(), A_indptr.data());
  data->l = lower_bounds.data();
  data->u = upper_bounds.data();

  // 设置求解器
  c_int exitflag = osqp_setup(&work, data, settings);
  if (exitflag != 0) {
    RCLCPP_ERROR(logger_, "OSQP setup failed with code: %lld", exitflag);
    
    // 清理内存
    if (data->A) c_free(data->A);
    if (data->P) c_free(data->P);
    c_free(data);
    c_free(settings);
    return u;
  }

  // 求解
  exitflag = osqp_solve(work);
  auto status = work->info->status_val;

  if (work && work->solution) {
  // RCLCPP_INFO(logger_, "🔥 OSQP解: [%.3f,%.3f,%.3f,...]", 
  //             work->solution->x[0], work->solution->x[1], work->solution->x[2]);
}
  // RCLCPP_INFO(logger_, "🔥 约束条件:");
  // RCLCPP_INFO(logger_, "  控制量约束: min=[%.2f,%.2f,%.2f], max=[%.2f,%.2f,%.2f]",
  //             u_min[0], u_min[1], u_min[2], u_max[0], u_max[1], u_max[2]);
  // RCLCPP_INFO(logger_, "  控制增量约束: min=[%.2f,%.2f,%.2f], max=[%.2f,%.2f,%.2f]",
  //             du_min[0], du_min[1], du_min[2], du_max[0], du_max[1], du_max[2]);

  // --------------------------------------------------------
  // 2. 生成并发布预测轨迹 (Visualization - The Green Line)
  // --------------------------------------------------------
  // 这里必须用 robot_pose_global，否则绿线会画在地图原点 (0,0)
  if (exitflag == 0 && (status == OSQP_SOLVED || status == OSQP_SOLVED_INACCURATE) && 
      work && work->solution && work->solution->x) {
    
    // 获取节点用于获取时间戳
    auto node = node_.lock();
    if (node && mpc_trajectory_pub_) {
      nav_msgs::msg::Path mpc_trajectory;
      mpc_trajectory.header.frame_id = "map";
      mpc_trajectory.header.stamp = node->now();

      // 初始化累加器为上一时刻的绝对速度
      double current_x = robot_pose_global[0];
      double current_y = robot_pose_global[1];
      double current_theta = robot_pose_global[2];

      // 初始化速度：从上一时刻的控制量开始
      double sim_vx = u_prev[0];
      double sim_vy = u_prev[1];
      double sim_w  = u_prev[2];
            
      // 预测 predict_time_domain_ 步
      for (int i = 0; i < predict_time_domain_; i++) {        
        //  1. 更新控制量（累加增量）
        if (i < control_time_domain_) {
            // work->solution->x 存储的是优化变量 (在这里看来是相对于 du_p + u_r 的偏差值)
            // 根据约束构造: U_min <= x + du_p + u_r <= U_max
            // 所以实际控制量 u = x + du_p + u_r
            
            double du_vx = work->solution->x[U_DIM * i + 0];
            double du_vy = work->solution->x[U_DIM * i + 1];
            double du_w  = work->solution->x[U_DIM * i + 2];
            
            // 🔥🔥🔥 关键修改：累加增量到当前速度 🔥🔥🔥
            sim_vx += du_vx;
            sim_vy += du_vy;
            sim_w  += du_w;
        }
            // 超过控制时域后，current_v_x 保持为最后一次计算的值，继续进行运动学推演           
        
        // 2. 运动学更新 (Global Frame)
        double cos_th = cos(current_theta);
        double sin_th = sin(current_theta);
        
        double dx_global = sim_vx * cos_th - sim_vy * sin_th;
        double dy_global = sim_vx * sin_th + sim_vy * cos_th;

        current_x += dx_global * control_dt_;
        current_y += dy_global * control_dt_;
        current_theta += sim_w * control_dt_;

        // 3. 转换为 PoseStamped 并加入路径
        geometry_msgs::msg::PoseStamped pose;
        pose.header = mpc_trajectory.header;        
        pose.pose.position.x = current_x;
        pose.pose.position.y = current_y;
        pose.pose.position.z = 0.1;
        pose.pose.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0,0,1), current_theta));
                
        mpc_trajectory.poses.push_back(pose);
      }      
      // 发布 MPC 预测轨迹
      mpc_trajectory_pub_->publish(mpc_trajectory);
    }
  }
  
  // --------------------------------------------------------
  // 3. 计算并返回最终控制量
  // --------------------------------------------------------
  if (exitflag == 0 && (status == OSQP_SOLVED || status == OSQP_SOLVED_INACCURATE)) {
      if (work->solution && work->solution->x) {
        u[0] = work->solution->x[0] + u_prev[0]; //+ u_r[0];
        u[1] = work->solution->x[1] + u_prev[1]; //+ u_r[1];
        u[2] = work->solution->x[2] + u_prev[2]; //+ u_r[2];
      }
      //RCLCPP_INFO(logger_, "✅ OSQP求解成功，状态: %s", work->info->status);
      // RCLCPP_INFO(logger_, "   优化控制量: u=[%.3f, %.3f, %.3f]", u[0], u[1], u[2]);
      //RCLCPP_INFO(logger_, "   求解时间: %.2fms", work->info->run_time * 1000);

    } else {
      RCLCPP_WARN(logger_, "❌ OSQP求解失败，状态: %s", work->info->status);
      try {
      Eigen::LLT<Eigen::MatrixXd> llt(P);

      if (llt.info() == Eigen::Success) {
        Eigen::VectorXd du = -llt.solve(q).head(3);
        u[0] = du[0] + u_prev[0]; // + u_r[0];
        u[1] = du[1] + u_prev[1]; // + u_r[1];
        u[2] = normalizeAngle(du[2] + u_prev[2]); // + u_r[2]);
        RCLCPP_WARN(logger_, "   使用回退方案: u=[%.3f, %.3f, %.3f]", u[0], u[1], u[2]);
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(logger_, "Fallback solution also failed: %s", e.what());
    // 保持u为初始的零值
    }
  }
  
  // 清理OSQP工作空间
    osqp_cleanup(work);
    c_free(data->A);
    c_free(data->P);
    c_free(data);
    c_free(settings);

   return u;
}

// ===================== 辅助函数实现 =====================
std::vector<geometry_msgs::msg::PoseStamped> MPCController::prune(
    const geometry_msgs::msg::PoseStamped & robot_pose) {
    
    std::vector<geometry_msgs::msg::PoseStamped> pruned_path;
    
    if (global_plan_.empty()) {
        return pruned_path;
    }

// ========== 修改开始：限制搜索窗口 ==========
    // 限制最大向前搜索步数（例如 50 个点），防止跳到路径的另一段
    // 假设路径分辨率 0.05m，50个点是 2.5m，足够覆盖一般定位误差
    // size_t search_window = static_cast<size_t>(prune_window_size_); // 限制最大向前搜索

    // 1. 严格的索引递增保护
    // 我们假设一个控制周期内，机器人不可能跑超过 20 个点（假设分辨率0.05m，就是1米）
    size_t search_limit = 20;

    // 如果上次的索引已经很靠后了，重置或者保护
    if (last_closest_index_ >= global_plan_.size()) last_closest_index_ = 0;

    // 起点：上次找到的最近点
    size_t search_start = last_closest_index_;

    // 终点：起点 + 窗口大小，但不能超过路径总长
    size_t search_end = std::min(global_plan_.size(), search_start + search_limit);

    // // 如果重置了路径或者上次索引越界，从头开始搜
    // if (search_start >= global_plan_.size()) {
    //     search_start = 0;
    //     search_end = std::min(global_plan_.size(), search_window);
    // }
    
    size_t closest_idx = last_closest_index_;
    double min_dist_sq = std::numeric_limits<double>::max();
    
    // 2. 在受限窗口内搜索
    for (size_t i = search_start; i < search_end; ++i) {
        double dx = global_plan_[i].pose.position.x - robot_pose.pose.position.x;
        double dy = global_plan_[i].pose.position.y - robot_pose.pose.position.y;
        double dist_sq = dx*dx + dy*dy; // 使用平方比较更快
        
        if (dist_sq < min_dist_sq && dist_sq < 4.0) { // 使用 < 倾向于选后面的点，防止卡顿
            min_dist_sq = dist_sq;
            closest_idx = i;
        }
    }
    
    // 3. 只有当新索引合理时才更新 (防止突然跳变超过阈值，除非是刚开始)
    // 增加一个保护：如果计算出的最近点距离机器人太远(>1.0m)，说明定位或路径有问题，暂时不更新索引
    if (min_dist_sq < 1.0) {
        last_closest_index_ = closest_idx;
    } else {
        // 没找到合适的，就用上一次的，防止突然变短
        closest_idx = last_closest_index_;
    } 

    // 4. 填充路径（只取局部一段，比如 3米）
    double path_len = 0.0;
    for (size_t i = closest_idx; i < global_plan_.size(); ++i) {
        pruned_path.push_back(global_plan_[i]);
        
        // 累积长度，不要把几公里外的路径都塞进去，没意义且费算力
        if (i > closest_idx) {
            path_len += std::hypot(
                global_plan_[i].pose.position.x - global_plan_[i-1].pose.position.x,
                global_plan_[i].pose.position.y - global_plan_[i-1].pose.position.y
            );
        }
        if (path_len > 3.0) break; // 只取 3米长的局部路径
    }    

    // 调试日志：如果发现索引接近末尾，打印警告
    // if (global_plan_.size() - closest_idx < 10) {
    //     RCLCPP_WARN(logger_, "Pruned path is very short! Size: %zu", pruned_path.size());
    // }
    
    return pruned_path;
}    
    

void MPCController::getLookAheadPoint(
    double lookahead_dist,
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const std::vector<geometry_msgs::msg::PoseStamped> & path,
    Point3d* lookahead_pt,
    double* kappa) {

    *kappa = 0.0; // 初始化
    
    if (path.empty()) {
        // 如果没有路径，返回机器人当前位置
        *lookahead_pt = Point3d(robot_pose.pose.position.x,
                                robot_pose.pose.position.y,
                                tf2::getYaw(robot_pose.pose.orientation));
        *kappa = 0.0;
        RCLCPP_WARN(logger_, "Path empty, using robot pose as lookahead");
        return;
    }
    
    if (!path.empty()) {
    // 计算一下裁剪后路径的总长度
    double path_total_len = 0.0;
      for(size_t i=0; i<path.size()-1; ++i) {
          path_total_len += std::hypot(path[i+1].pose.position.x - path[i].pose.position.x, 
                                      path[i+1].pose.position.y - path[i].pose.position.y);
      }
    
      // 如果还没找到点，或者刚进入函数，打印一下
      auto node_ptr = node_.lock();
      if (node_ptr) {
          RCLCPP_INFO_THROTTLE(logger_, *node_ptr->get_clock(), 1000,
              "Pruned Path Analysis: Points=%zu, Total Length=%.2fm, Target Lookahead=%.2fm",
              path.size(), path_total_len, lookahead_dist);
      }
    }

    bool found = false;

    // 1. 初始化累计距离为机器人到路径第一个点(最近点)的距离
    // 这样如果机器人离路径远，前瞻点就不会跑得太远
    double dx_first = path[0].pose.position.x - robot_pose.pose.position.x;
    double dy_first = path[0].pose.position.y - robot_pose.pose.position.y;
    double accumulated_dist = std::hypot(dx_first, dy_first);

    // 2. 沿路径累积距离查找
    for (size_t i = 0; i < path.size() - 1; ++i) {
        double dx = path[i+1].pose.position.x - path[i].pose.position.x;
        double dy = path[i+1].pose.position.y - path[i].pose.position.y;
        accumulated_dist += std::hypot(dx, dy);
        
        if (accumulated_dist >= lookahead_dist) {
            // 1. 获取坐标
            double px = path[i+1].pose.position.x;
            double py = path[i+1].pose.position.y;
            
            // 2. 🔥 核心修复：手动计算路径切线方向
            // 不要在信 path[i].orientation 了，那个可能是假的！
            // 我们用当前点和上一个点（或者下一个点）的连线来算角度
            double dx_path = px - path[i].pose.position.x;
            double dy_path = py - path[i].pose.position.y;
            
            // 使用 atan2(y, x) 计算真实的几何朝向
            double path_yaw = std::atan2(dy_path, dx_path);

            // 3. 赋值
            *lookahead_pt = Point3d(px, py, path_yaw);            
            
            // 计算曲率 (保持原逻辑)
            // 只有当路径点足够多时才计算
            int step = 3; // 步长，如果路径点很密（如0.01m），可以设为 5 或 10
            if (i >= step && i + step < path.size()) {
                const auto& p1 = path[i-step].pose.position;
                const auto& p2 = path[i].pose.position;
                const auto& p3 = path[i+step].pose.position;
                
                double angle1 = std::atan2(p2.y - p1.y, p2.x - p1.x);
                double angle2 = std::atan2(p3.y - p2.y, p3.x - p2.x);
                double dist_seg = std::hypot(p3.x - p1.x, p3.y - p1.y); // 两端跨度
                
                if (dist_seg > 0.05) {
                    // normalizeAngle 确保角度差在 -pi 到 pi 之间
                    *kappa = normalizeAngle(angle2 - angle1) / dist_seg;
                }
            }            
            found = true;
            break;
        }
    }

    //         RCLCPP_DEBUG(logger_, "Found lookahead point at index %zu, dist=%.2f, kappa=%.3f", 
    //                      i, dist, *kappa);
    //         break;
    //     }
    // }
    
    // 如果没有找到，使用最后一个点
    if (!found) {
        const auto& last_pose = path.back();
        *lookahead_pt = Point3d(last_pose.pose.position.x,
                                last_pose.pose.position.y,
                                tf2::getYaw(last_pose.pose.orientation));
        *kappa = 0.0;
        RCLCPP_INFO(logger_, "No lookahead found, using last point, kappa=0.0");
        // 如果需要，可以在这里打印 debug，看看是否是因为路径真得太短
    }
}


double MPCController::normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double MPCController::getYawAngle(const geometry_msgs::msg::PoseStamped& pose) {
    return tf2::getYaw(pose.pose.orientation);
}

template<typename T>
T MPCController::clamp(const T& value, const T& min, const T& max) {
    return std::max(min, std::min(value, max));
}

}  // namespace controller
}  // namespace rmp