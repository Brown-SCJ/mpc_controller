#ifndef CONTROLLER__CONTROLLER_HPP_
#define CONTROLLER__CONTROLLER_HPP_

#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"  // 保留用于参数类型

#include "common/geometry/point.h"
#include "system_config/controller_protos/controller.pb.h"

namespace rmp {
namespace controller {

class Controller : public nav2_core::Controller {
public:
  Controller();
  virtual ~Controller();

  virtual void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & parent,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;
  // void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  virtual void setPlan(const nav_msgs::msg::Path & path) override = 0;
  virtual geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity/*,
    nav2_core::GoalChecker * goal_checker = nullptr */) override = 0;

  double getYawAngle(geometry_msgs::msg::PoseStamped& ps);
  bool shouldRotateToGoal(const geometry_msgs::msg::PoseStamped& cur,
                          const geometry_msgs::msg::PoseStamped& goal);
  bool shouldRotateToPath(double angle_to_path);
  double linearRegularization(double v_in, double v_d);
  double angularRegularization(double w_in, double w_d);
  
  void transformPose(std::shared_ptr<tf2_ros::Buffer> tf,
                     const std::string out_frame,
                     const geometry_msgs::msg::PoseStamped& in_pose,
                     geometry_msgs::msg::PoseStamped& out_pose) const;
  
  bool worldToMap(double wx, double wy, int& mx, int& my);
  
  std::vector<geometry_msgs::msg::PoseStamped> prune(const geometry_msgs::msg::PoseStamped & robot_pose);
  
  void getLookAheadPoint(double lookahead_dist,
                         geometry_msgs::msg::PoseStamped robot_pose_global,
                         const std::vector<geometry_msgs::msg::PoseStamped>& prune_plan,
                         common::geometry::Point3d* pt, double* kappa);

protected:
  pb::controller::Controller config_;
  double control_dt_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::vector<geometry_msgs::msg::PoseStamped> global_plan_;
  
  // Logger（ROS2）
  rclcpp::Logger logger_{rclcpp::get_logger("Controller")};
  
  // Node weak ptr（ROS2 lifecycle）
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
};

}  // namespace controller
}  // namespace rmp

#endif

