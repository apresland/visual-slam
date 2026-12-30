//
// Created by andy on 8/9/21.
//

#ifndef STEREO_SYSTEM_H
#define STEREO_SYSTEM_H

#include <memory>
#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <image_transport/image_transport.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "sequence.h"
#include "sensor/camera.h"
#include "context.h"

class System {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    explicit System(rclcpp::Node::SharedPtr node);
    bool Init();
    void Run();
private:

    void loadGroundTruthPoses();

    void publishLeftImage(const sensor_msgs::msg::Image::ConstSharedPtr &image);
    void publishRightImage(const sensor_msgs::msg::Image::ConstSharedPtr &image);
    void publishPose(Sophus::SE3d pose);

    void visualizeContext(const Context& context);

    std::string path_root_;
    std::string calibration_file_;
    std::string poses_file_;
    std::shared_ptr<Sequence> sequence_ = nullptr;
    std::vector<std::shared_ptr<Camera>> cameras_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    image_transport::ImageTransport image_trans_;
    image_transport::CameraPublisher image_pub_00_;
    image_transport::CameraPublisher image_pub_01_;
    nav_msgs::msg::Path path_msg_;
    nav_msgs::msg::Path path_msg_truth_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_truth_;
    bool initialized_ = false;

    image_transport::Publisher image_pub_keypoints_;
    image_transport::Publisher image_pub_features_;
    image_transport::Publisher image_pub_optical_flow_;


};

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

#endif //STEREO_SYSTEM_H
