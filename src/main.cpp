#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "system.h"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    // topics are published relative to the /stereo_odometer namespace
    auto node = std::make_shared<rclcpp::Node>("stereo_odometer_node", "stereo_odometer");
    std::shared_ptr<System> odometry = std::make_shared<System>(node);
    if (!odometry->Init()) {
        RCLCPP_ERROR(node->get_logger(), "Could not load the camera calibration file");
        rclcpp::shutdown();
        return 1;
    }
    odometry->Run();
    rclcpp::shutdown();
    return 0;
}
