#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

#include <array>
#include <iostream>

#ifndef BOXY_PID_H_NAME
#define BOXY_PID_H_NAME

struct PIDConfig {
    std::array<float, 6> Kp;
    std::array<float, 6> Kd;
    std::array<float, 6> Ki;
};

class BoxyPid {
    public:
    BoxyPid(const PIDConfig& config);
    std::array<float, 6> pid_control(std::array<float, 6> error, float dt);
    void set_PID_Config(const PIDConfig& config);
    
    private:
    void integrate_state(std::array<float, 6> error, float dt);
    
    std::array<float, 6> int_state;
    PIDConfig pidConfig;
};



geometry_msgs::msg::WrenchStamped boxy_pid(
    const std::shared_ptr<const nav_msgs::msg::Odometry> odom_msg,
    geometry_msgs::msg::PoseStamped pose_reference,
    geometry_msgs::msg::Twist vel_ref,
    geometry_msgs::msg::WrenchStamped wrench
);


#endif