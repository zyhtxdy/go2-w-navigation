#include <chrono>
#include <cmath>
#include <thread>

#include "gtest/gtest.h"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

using namespace std::chrono_literals;

TEST(WorkAlignment, PulsesStopBetweenCorrectionsAndCheckFootprintInterior)
{
  rclcpp::init(0, nullptr);
  {
    pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
    auto controller = loader.createSharedInstance("navigation_bringup::WorkAlignController");
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("alignment_test");
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("alignment_costmap");
    map->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
    map->set_parameter(rclcpp::Parameter("robot_radius", .25));
    map->configure();
    auto * grid = map->getCostmap();
    ASSERT_NE(grid, nullptr);
    grid->resizeMap(80, 80, .05, -2., -2.);
    controller->configure(node, "WorkAlign", tf, map);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.pose.orientation.w = 1.;
    auto target = pose;
    target.pose.position.x = .35;
    nav_msgs::msg::Path path;
    path.header = target.header;
    path.poses = {target};
    controller->setPlan(path);
    const geometry_msgs::msg::Twist stopped;
    EXPECT_EQ(controller->computeVelocityCommands(pose, stopped, nullptr).twist.linear.x, 0.);
    std::this_thread::sleep_for(760ms);
    auto cmd = controller->computeVelocityCommands(pose, stopped, nullptr).twist;
    EXPECT_GT(cmd.linear.x, 0.);
    EXPECT_LE(cmd.linear.x, .12);
    EXPECT_EQ(cmd.angular.z, 0.);
    std::this_thread::sleep_for(460ms);
    EXPECT_EQ(controller->computeVelocityCommands(pose, stopped, nullptr).twist.linear.x, 0.);
    std::this_thread::sleep_for(760ms);
    pose.pose.position.x = .05;
    unsigned int mx, my;
    ASSERT_TRUE(grid->worldToMap(.28, 0., mx, my));
    grid->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    EXPECT_THROW(controller->computeVelocityCommands(pose, stopped, nullptr),
      nav2_core::PlannerException);
    grid->setCost(mx, my, nav2_costmap_2d::FREE_SPACE);
    path.poses[0].pose.position.x = pose.pose.position.x;
    tf2::Quaternion rotation;
    rotation.setRPY(0., 0., .14);
    path.poses[0].pose.orientation = tf2::toMsg(rotation);
    controller->setPlan(path);
    std::this_thread::sleep_for(760ms);
    cmd = controller->computeVelocityCommands(pose, stopped, nullptr).twist;
    EXPECT_EQ(cmd.linear.x, 0.);
    EXPECT_GT(cmd.angular.z, 0.);
    EXPECT_LE(cmd.angular.z, .25);

    pose.pose.orientation = path.poses[0].pose.orientation;
    cmd = controller->computeVelocityCommands(pose, stopped, nullptr).twist;
    EXPECT_EQ(cmd.angular.z, 0.);
    controller->cleanup();
    map->cleanup();
  }
  rclcpp::shutdown();
}
