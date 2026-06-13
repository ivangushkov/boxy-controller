#include <chrono>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <array>

#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

#include "boxy_controller/boxy_pid.h"

using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
* member function as a callback from the timer. */

class BoxyController : public rclcpp::Node
{
  public: BoxyController() : Node("boxy_controller_node")
    {

        /*
        Ideally we want a node with the following functionality:
        1) Gets frame names, and an odometry topic
        2) Creates a subscriber for the topic and a publisher for the tf
        3) Callback on subscriber to blast the odometry over the publisher
        */ 
        
        //The frames and odom topic.
        
        this->declare_parameter("world_frame", "odom");
        this->declare_parameter("robot_id", "boxy");
        this->declare_parameter("odom_topic", "/boxy/odometry");
        this->declare_parameter("refs_topic", "/boxy/pose_ref");

        RCLCPP_INFO(this->get_logger(), "World frame given: '%s'", this->get_parameter("world_frame").as_string().c_str());
        RCLCPP_INFO(this->get_logger(), "Robot id frame given: '%s'", this->get_parameter("robot_id").as_string().c_str());
        RCLCPP_INFO(this->get_logger(), "Odom topic given: '%s'", this->get_parameter("odom_topic").as_string().c_str());


        // Fill the velocity references with zeros
        vel_reference.linear.x = 0.0;
        vel_reference.linear.y = 0.0;
        vel_reference.linear.z = 0.0;

        vel_reference.angular.x = 0.0;
        vel_reference.angular.y = 0.0;
        vel_reference.angular.z = 0.0;
        
        subscription_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        this->get_parameter("odom_topic").as_string(), 10,
        std::bind(&BoxyController::handle_odom, this, std::placeholders::_1));

        subscription_refs_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        this->get_parameter("refs_topic").as_string(), 10,
        std::bind(&BoxyController::handle_refs, this, std::placeholders::_1));

        publisher_cmd_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>("/boxy/command_wrench", 10);
        
        
    }

  private:
    void handle_odom(const std::shared_ptr<const nav_msgs::msg::Odometry> msg)
    {
      
      if (!have_refs_) {

        // initialize refs as "hold pose"
        pose_reference.header = msg->header;
        pose_reference.pose = msg->pose.pose;

        have_refs_ = true;
      }
      // Get the body wrenches from the PID controller
      geometry_msgs::msg::WrenchStamped wrench;

      wrench.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
      wrench.header.frame_id = msg->header.frame_id;
      wrench = boxy_pid(msg, pose_reference, vel_reference, wrench);

      publisher_cmd_->publish(wrench);
    }

    void handle_refs(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> msg) {

      pose_reference = *msg;
      have_refs_ = true;
    }

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_odom_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_refs_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr publisher_cmd_;
    
    std::string child_frame_id;
    
    geometry_msgs::msg::PoseStamped pose_reference;
    geometry_msgs::msg::Twist vel_reference;

    bool have_refs_ = false;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BoxyController>());
  rclcpp::shutdown();
  return 0;
}