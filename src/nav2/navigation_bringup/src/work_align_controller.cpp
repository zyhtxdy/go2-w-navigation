#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace navigation_bringup
{
class WorkAlignController : public nav2_core::Controller
{
  using Clock = std::chrono::steady_clock;

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    const auto node = parent.lock();
    tf_ = std::move(tf);
    map_ = std::move(map);
    const auto parameter = [&](const std::string & key, double value) {
        const auto full = name + "." + key;
        if (!node->has_parameter(full)) {node->declare_parameter(full, value);}
        return node->get_parameter(full).as_double();
      };
    min_v_ = parameter("min_linear_speed", .06);
    min_w_ = parameter("min_angular_speed", .10);
    if (!std::isfinite(min_v_) || min_v_ <= 0 || min_v_ > .12 ||
      !std::isfinite(min_w_) || min_w_ <= 0 || min_w_ > .25)
    {
      throw nav2_core::PlannerException("WorkAlign: invalid minimum speed");
    }
  }

  void cleanup() override {map_.reset(); tf_.reset();}
  void activate() override {}
  void deactivate() override {}

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (path.poses.empty()) {throw nav2_core::PlannerException("WorkAlign: empty target");}
    target_ = path.poses.back();
    target_.header.frame_id = path.header.frame_id;
    start_ = Clock::now();
    pulse_end_ = start_;
    settle_end_ = start_ + std::chrono::milliseconds(750);
    pulse_ = geometry_msgs::msg::Twist();
    have_goal_ = false;
    expected_step_ = 0.;
    linear_gain_ = angular_gain_ = 1.;
    moves_ = 0;
  }

  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    limit_ = !std::isfinite(limit) ? 0. : limit == 0. ? .12 :
      std::clamp(percentage ? .12 * limit / 100. : limit, 0., .12);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker *) override
  {
    geometry_msgs::msg::TwistStamped output;
    output.header = pose.header;
    const auto now = Clock::now();
    if (now - start_ > std::chrono::seconds(40) || moves_ >= 40) {
      throw nav2_core::PlannerException("WorkAlign: alignment budget exhausted");
    }
    auto target = target_;
    target.header.stamp = builtin_interfaces::msg::Time{};
    geometry_msgs::msg::PoseStamped goal;
    if (!nav2_util::transformPoseInTargetFrame(target, goal, *tf_, pose.header.frame_id, .05)) {
      stopPulse(now);
      throw nav2_core::PlannerException("WorkAlign: target transform unavailable");
    }
    const double yaw = tf2::getYaw(pose.pose.orientation);
    const double goal_yaw = tf2::getYaw(goal.pose.orientation);
    const double dx = goal.pose.position.x - pose.pose.position.x;
    const double dy = goal.pose.position.y - pose.pose.position.y;
    const double distance = std::hypot(dx, dy);
    const double yaw_error = wrap(goal_yaw - yaw);
    const double longitudinal = std::cos(goal_yaw) * dx + std::sin(goal_yaw) * dy;
    const double lateral = -std::sin(goal_yaw) * dx + std::cos(goal_yaw) * dy;
    if (!std::isfinite(distance) || !std::isfinite(yaw_error) || distance > 1.0) {
      stopPulse(now);
      throw nav2_core::PlannerException("WorkAlign: target outside alignment range");
    }
    if (!have_goal_) {
      first_goal_ = goal.pose;
      have_goal_ = true;
    }
    if (std::hypot(first_goal_.position.x - goal.pose.position.x,
        first_goal_.position.y - goal.pose.position.y) > .04 ||
      std::abs(wrap(tf2::getYaw(first_goal_.orientation) - goal_yaw)) > .025)
    {
      stopPulse(now);
      throw nav2_core::PlannerException("WorkAlign: localization changed during alignment");
    }
    // Stop an ongoing pulse as soon as both external acceptance bounds are met.
    if (distance <= .05 && std::abs(yaw_error) <= M_PI / 180.) {
      stopPulse(now);
      requireClear(pose.pose, output.twist, velocity, now);
      return output;
    }
    if (now >= pulse_end_) {
      if (now < settle_end_ || std::hypot(velocity.linear.x, velocity.linear.y) >= .025 ||
        std::abs(velocity.angular.z) >= .035)
      {
        requireClear(pose.pose, output.twist, velocity, now);
        return output;
      }
      updateResponse(pose.pose);
      const bool close = distance <= .20;
      if (close && distance > .05 && std::abs(lateral) > .045) {
        throw nav2_core::PlannerException("WorkAlign: lateral error requires a new approach");
      }
      if (distance > .05 && longitudinal <= 0.) {
        throw nav2_core::PlannerException("WorkAlign: overshot target; forward approach required");
      }
      const double heading = distance <= .05 || close ? goal_yaw :
        goal_yaw + std::clamp(std::atan2(lateral, longitudinal), -.26, .26);
      const double angle = wrap(heading - yaw);
      pulse_ = geometry_msgs::msg::Twist();
      double duration = 0.;
      if (std::abs(angle) > (close ? .012 : .08)) {
        if (std::abs(angle) > .6) {
          throw nav2_core::PlannerException("WorkAlign: entry heading requires a new approach");
        }
        pulse_.angular.z = std::copysign(std::clamp(1.5 * std::abs(angle), min_w_, .25), angle);
        duration = std::abs(angle / pulse_.angular.z) / angular_gain_;
      } else if (distance > .05 && longitudinal > 0.) {
        if (limit_ < min_v_) {
          throw nav2_core::PlannerException("WorkAlign: speed limit below calibrated motion threshold");
        }
        pulse_.linear.x = std::clamp(longitudinal, min_v_, limit_);
        duration = longitudinal / (pulse_.linear.x * linear_gain_);
      } else {
        return output;
      }
      // Allow the existing velocity smoother to ramp up and stop between pulses.
      const double pulse_seconds = std::clamp(duration - .10, .15, .45);
      pulse_end_ = now + std::chrono::milliseconds(static_cast<int>(1000 * pulse_seconds));
      settle_end_ = pulse_end_ + std::chrono::milliseconds(750);
      pulse_start_ = pose.pose;
      expected_step_ = pulse_seconds * (pulse_.linear.x > 0. ? pulse_.linear.x :
        std::abs(pulse_.angular.z));
      ++moves_;
    }
    requireClear(pose.pose, pulse_, velocity, now);
    output.twist = pulse_;
    return output;
  }

private:
  static double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

  void stopPulse(Clock::time_point now)
  {
    pulse_end_ = now;
    settle_end_ = now + std::chrono::milliseconds(750);
    expected_step_ = 0.;
  }

  void updateResponse(const geometry_msgs::msg::Pose & pose)
  {
    if (expected_step_ <= 0.) {return;}
    const double yaw_start = tf2::getYaw(pulse_start_.orientation);
    const bool translating = pulse_.linear.x > 0.;
    const double motion = translating ?
      (pose.position.x - pulse_start_.position.x) * std::cos(yaw_start) +
      (pose.position.y - pulse_start_.position.y) * std::sin(yaw_start) :
      wrap(tf2::getYaw(pose.orientation) - yaw_start) * std::copysign(1., pulse_.angular.z);
    double & gain = translating ? linear_gain_ : angular_gain_;
    if (motion > (translating ? .003 : .006)) {
      gain = .75 * gain + .25 * std::clamp(motion / expected_step_, .45, 1.6);
    }
    expected_step_ = 0.;
  }

  void requireClear(const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Twist & command,
    const geometry_msgs::msg::Twist & velocity, Clock::time_point now)
  {
    if (!sweepClear(pose, command, velocity)) {
      stopPulse(now);
      throw nav2_core::PlannerException("WorkAlign: local footprint sweep blocked");
    }
  }

  bool sweepClear(const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Twist & command,
    const geometry_msgs::msg::Twist & velocity)
  {
    auto * grid = map_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const auto footprint = map_->getRobotFootprint();
    if (!map_->isCurrent() || footprint.size() < 3) {return false;}
    double x = pose.position.x, y = pose.position.y, yaw = tf2::getYaw(pose.orientation);
    const double v = std::abs(command.linear.x) >= std::abs(velocity.linear.x) ?
      command.linear.x : velocity.linear.x;
    const double side_v = velocity.linear.y;
    const double w = std::abs(command.angular.z) >= std::abs(velocity.angular.z) ?
      command.angular.z : velocity.angular.z;
    if (!std::isfinite(v) || !std::isfinite(w) || !std::isfinite(side_v)) {return false;}
    // Cover one short pulse plus the braking interval, including the interior.
    for (int i = 0; i <= 20; ++i) {
      std::vector<nav2_costmap_2d::MapLocation> polygon;
      for (const auto & point : footprint) {
        nav2_costmap_2d::MapLocation cell;
        if (!grid->worldToMap(x + point.x * std::cos(yaw) - point.y * std::sin(yaw),
            y + point.x * std::sin(yaw) + point.y * std::cos(yaw), cell.x, cell.y))
        {
          return false;
        }
        polygon.push_back(cell);
      }
      std::vector<nav2_costmap_2d::MapLocation> cells;
      grid->convexFillCells(polygon, cells);
      if (cells.empty() || std::any_of(cells.begin(), cells.end(), [&](const auto & cell) {
          return grid->getCost(cell.x, cell.y) >= nav2_costmap_2d::LETHAL_OBSTACLE;
        }))
      {
        return false;
      }
      x += .05 * (v * std::cos(yaw) - side_v * std::sin(yaw));
      y += .05 * (v * std::sin(yaw) + side_v * std::cos(yaw));
      yaw += .05 * w;
    }
    return true;
  }

  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  geometry_msgs::msg::PoseStamped target_;
  geometry_msgs::msg::Pose first_goal_;
  geometry_msgs::msg::Pose pulse_start_;
  geometry_msgs::msg::Twist pulse_;
  Clock::time_point start_, pulse_end_, settle_end_;
  bool have_goal_{false};
  double min_v_{.06}, min_w_{.1}, limit_{.12};
  double expected_step_{0.}, linear_gain_{1.}, angular_gain_{1.};
  int moves_{0};
};
}  // namespace navigation_bringup

PLUGINLIB_EXPORT_CLASS(navigation_bringup::WorkAlignController, nav2_core::Controller)
