#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"

#include "boxy_controller/boxy_pid.h"

#include <array>
#include <iostream>


BoxyPid::BoxyPid(const PIDConfig& config) {

    // Initialize with the config provided
    this->set_PID_config(config);

};

void BoxyPid::set_PID_config() {
    pidConfig = *config;
};

void BoxyPid::integrate_state(std::array<float, 6> error, float dt) {
    int_state += error * dt;
};

std::array<float, 6> BoxyPid::pid_control(std::array<float, 6> error, std::array<float, 6> vel_error, float dt) {

    std::array<float, 6> ctrl{0.0};

    this->integrate_state(std::array<float, 6> error, float dt);

    for (int i; i<6; i++) {
        ctrl[i] = - pidConfig.Kp[i] * error[i] - pidConfig.Kd[i] * vel_error[i] - pidConfig.Ki[i] * int_state[i]; 
    }

    return ctrl;
};

geometry_msgs::msg::WrenchStamped boxy_pid(
    const std::shared_ptr<const nav_msgs::msg::Odometry> odom_msg,
    geometry_msgs::msg::PoseStamped pose_reference,
    geometry_msgs::msg::Twist vel_ref,
    geometry_msgs::msg::WrenchStamped wrench) {
    
    // Extract reference and state signals
    std::cout << "Hello from the pid!" << std::endl;
    
    return wrench;
};
