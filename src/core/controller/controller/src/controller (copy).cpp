#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "common/geometry/angles.h"
#include "common/geometry/point.h"
#include "common/math/math_helper.h"

#include "controller/controller.hpp"
#include "system_config/system_config.h"

using namespace rmp::common::math;
using namespace rmp::common::geometry;

namespace rmp {
namespace controller {

Controller::Controller()
  : config_(system_config::SystemConfigPtr::Instance()->configure().controller())
  , costmap_ros_(nullptr) {
  control_dt_ = 1.0 / config_.control_frequency();
}

Controller::~Controller() {
}
/*
void Controller::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
*/
void Controller::configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros) {

  //auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock node in Controller::configure");
  }

  node_ = node;
  //node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  logger_ = node->get_logger();

  RCLCPP_INFO(logger_, "Controller configured with odom frame: %s", config_.odom_frame().c_str());
}

void Controller::cleanup() {
  costmap_ros_.reset();
  tf_.reset();
  global_plan_.clear();
  RCLCPP_INFO(logger_, "Controller cleaned up");
}

void Controller::activate() {
  RCLCPP_INFO(logger_, "Controller activated");
}

void Controller::deactivate() {
  RCLCPP_INFO(logger_, "Controller deactivated");
}
/*
void Controller::setSpeedLimit(const double & speed_limit, const bool & percentage) {
  RCLCPP_INFO(logger_, "Speed limit: %.2f (%s)", speed_limit, percentage ? "percentage" : "absolute");
}
*/
double Controller::getYawAngle(geometry_msgs::msg::PoseStamped& ps) {
  return tf2::getYaw(ps.pose.orientation);
}

bool Controller::shouldRotateToGoal(const geometry_msgs::msg::PoseStamped& cur,
                                    const geometry_msgs::msg::PoseStamped& goal) {
  return std::hypot(cur.pose.position.x - goal.pose.position.x,
                    cur.pose.position.y - goal.pose.position.y) <
         config_.goal_dist_tolerance();
}

bool Controller::shouldRotateToPath(double angle_to_path) {
  return angle_to_path > config_.rotate_tolerance();
}

double Controller::linearRegularization(double v_in, double v_d) {
  double v_inc = v_d - v_in;
  if (std::fabs(v_inc) > config_.max_linear_velocity_increment()) {
    v_inc = std::copysign(config_.max_linear_velocity_increment(), v_inc);
  }
  double v_cmd = v_in + v_inc;
  if (std::fabs(v_cmd) > config_.max_linear_velocity()) {
    v_cmd = std::copysign(config_.max_linear_velocity(), v_cmd);
  } else if (std::fabs(v_cmd) < config_.min_linear_velocity()) {
    v_cmd = std::copysign(config_.min_linear_velocity(), v_cmd);
  }
  return v_cmd;
}

double Controller::angularRegularization(double w_in, double w_d) {
  if (std::fabs(w_d) > config_.max_angular_velocity()) {
    w_d = std::copysign(config_.max_angular_velocity(), w_d);
  }
  double w_inc = w_d - w_in;
  if (std::fabs(w_inc) > config_.max_angular_velocity_increment()) {
    w_inc = std::copysign(config_.max_angular_velocity_increment(), w_inc);
  }
  double w_cmd = w_in + w_inc;
  if (std::fabs(w_cmd) > config_.max_angular_velocity()) {
    w_cmd = std::copysign(config_.max_angular_velocity(), w_cmd);
  } else if (std::fabs(w_cmd) < config_.min_angular_velocity()) {
    w_cmd = std::copysign(config_.min_angular_velocity(), w_cmd);
  }
  return w_cmd;
}

void Controller::transformPose(std::shared_ptr<tf2_ros::Buffer> tf,
                               const std::string out_frame,
                               const geometry_msgs::msg::PoseStamped& in_pose,
                               geometry_msgs::msg::PoseStamped& out_pose) const {
  if (in_pose.header.frame_id == out_frame) {
    out_pose = in_pose;
    return;
  }
  try {
    tf->transform(in_pose, out_pose, out_frame);
    out_pose.header.frame_id = out_frame;
  } catch (tf2::TransformException& ex) {
    RCLCPP_ERROR(logger_, "Transform failed: %s", ex.what());
    out_pose = in_pose;
  }
}

bool Controller::worldToMap(double wx, double wy, int& mx, int& my) {
  if (!costmap_ros_) return false;
  auto costmap = costmap_ros_->getCostmap();
  if (!costmap) return false;
  unsigned int mx_u, my_u;
  bool flag = costmap->worldToMap(wx, wy, mx_u, my_u);
  mx = static_cast<int>(mx_u);
  my = static_cast<int>(my_u);
  return flag;
}

std::vector<geometry_msgs::msg::PoseStamped>
Controller::prune(const geometry_msgs::msg::PoseStamped& robot_pose_global) {
  auto calPoseDistance = [](const geometry_msgs::msg::PoseStamped& ps_1,
                            const geometry_msgs::msg::PoseStamped& ps_2) {
    return std::hypot(ps_1.pose.position.x - ps_2.pose.position.x,
                      ps_1.pose.position.y - ps_2.pose.position.y);
  };

  auto firstIntegratedDistance =
      [](std::vector<geometry_msgs::msg::PoseStamped>::iterator begin,
         std::vector<geometry_msgs::msg::PoseStamped>::iterator end,
         std::function<double(const geometry_msgs::msg::PoseStamped&,
                              const geometry_msgs::msg::PoseStamped&)>
             dist,
         double cmp_val) {
        if (begin == end) return end;
        double d = 0.0;
        for (auto it = begin; it != end - 1; it++) {
          d += dist(*it, *(it + 1));
          if (d > cmp_val) return it + 1;
        }
        return end;
      };

  auto getMinFuncVal = [](std::vector<geometry_msgs::msg::PoseStamped>::iterator begin,
                          std::vector<geometry_msgs::msg::PoseStamped>::iterator end,
                          std::function<double(const geometry_msgs::msg::PoseStamped&)> cal) {
    if (begin == end) return end;
    auto min_val = cal(*begin);
    auto min_iter = begin;
    for (auto it = ++begin; it != end; it++) {
      auto val = cal(*it);
      if (val <= min_val) {
        min_val = val;
        min_iter = it;
      }
    }
    return min_iter;
  };

  auto closest_pose_upper_bound =
      firstIntegratedDistance(global_plan_.begin(), global_plan_.end(), calPoseDistance,
                              costmap_ros_->getCostmap()->getSizeInMetersX() / 2.0);

  auto transform_begin = getMinFuncVal(global_plan_.begin(), closest_pose_upper_bound,
                                       [&](const geometry_msgs::msg::PoseStamped& ps) {
                                         return calPoseDistance(robot_pose_global, ps);
                                       });

  std::vector<geometry_msgs::msg::PoseStamped> prune_path;
  for (auto it = transform_begin; it < global_plan_.end(); it++)
    prune_path.push_back(*it);

  global_plan_.erase(std::begin(global_plan_), transform_begin);
  return prune_path;
}

void Controller::getLookAheadPoint(
    double lookahead_dist,
    geometry_msgs::msg::PoseStamped robot_pose_global,
    const std::vector<geometry_msgs::msg::PoseStamped>& prune_plan,
    common::geometry::Point3d* pt, double* kappa) {
  double rx = robot_pose_global.pose.position.x;
  double ry = robot_pose_global.pose.position.y;

  auto goal_pose_it = std::find_if(
      prune_plan.begin(), prune_plan.end(),
      [&](const geometry_msgs::msg::PoseStamped& ps) {
        return std::hypot(ps.pose.position.x - robot_pose_global.pose.position.x,
                          ps.pose.position.y - robot_pose_global.pose.position.y) >=
               lookahead_dist;
      });

  if (goal_pose_it == prune_plan.end()) {
    goal_pose_it = std::prev(prune_plan.end());
    pt->setX(goal_pose_it->pose.position.x);
    pt->setY(goal_pose_it->pose.position.y);
    pt->setTheta(std::atan2(pt->y() - ry, pt->x() - rx));
    *kappa = 0.0;
  } else {
    double px, py;
    double gx = goal_pose_it->pose.position.x;
    double gy = goal_pose_it->pose.position.y;
    if (goal_pose_it == prune_plan.begin()) {
      px = rx;
      py = ry;
    } else {
      auto prev_pose_it = std::prev(goal_pose_it);
      px = prev_pose_it->pose.position.x;
      py = prev_pose_it->pose.position.y;
    }
    common::geometry::Vec2d prev_p(px - rx, py - ry);
    common::geometry::Vec2d goal_p(gx - rx, gy - ry);
    std::vector<rmp::common::geometry::Vec2d> i_points =
        circleSegmentIntersection(prev_p, goal_p, lookahead_dist);
    double dist_to_goal = std::numeric_limits<double>::max();
    for (const auto& i_point : i_points) {
      double dist = std::hypot(i_point.x() + rx - gx, i_point.y() + ry - gy);
      if (dist < dist_to_goal) {
        dist_to_goal = dist;
        pt->setX(i_point.x() + rx);
        pt->setY(i_point.y() + ry);
      }
    }
    auto next_pose_it = std::next(goal_pose_it);
    if (next_pose_it != prune_plan.end()) {
      common::geometry::Vec2d p1(px, py), p2(gx, gy),
          p3(next_pose_it->pose.position.x, next_pose_it->pose.position.y);
      *kappa = arcCenter(p1, p2, p3, false);
    } else {
      *kappa = 0.0;
    }
    pt->setTheta(std::atan2(gy - py, gx - px));
  }
}

}  // namespace controller
}  // namespace rmp

