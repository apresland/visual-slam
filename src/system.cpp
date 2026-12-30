#include <memory>
#include <thread>
#include <fstream>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/header.hpp>
#include "system.h"
#include "visualization.h"
#include "frontend.h"
#include "backend.h"
#include "solve/matcher.h"
#include "solve/triangulator.h"
#include "solve/estimation.h"

System::System(rclcpp::Node::SharedPtr node)
    : node_(node)
    , image_trans_(*node_)
    , path_root_(node->declare_parameter<std::string>("sequence_path", "/data/kitti/odometry/dataset/sequences/00"))
    , calibration_file_(path_root_ + "/calib.txt")
    , poses_file_(node->declare_parameter<std::string>("poses_file", "/data/kitti/odometry/dataset/poses/00.txt")) {

    image_pub_00_ = image_trans_.advertiseCamera("grayscale/left/image", 1);
    image_pub_01_ = image_trans_.advertiseCamera("grayscale/right/image", 1);
    executor_.add_node(node_);

    pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 1);
    path_publisher_ = node_->create_publisher<nav_msgs::msg::Path>("path", 1);
    path_publisher_truth_ = node_->create_publisher<nav_msgs::msg::Path>("path_truth", 1);

    image_pub_keypoints_ = image_trans_.advertise("keypoints", 1);
    image_pub_features_ = image_trans_.advertise("features", 1);
    image_pub_optical_flow_ = image_trans_.advertise("optical_flow", 1);
}

bool System::Init() {
    sequence_ = std::make_shared<Sequence>(path_root_);
    sequence_->Init();
    std::ifstream fin(calibration_file_);
    if (!fin) {return false;}
    for (int i = 0; i < 4; ++i) {
        char camera_name[3];
        for (int k = 0; k < 3; ++k) { fin >> camera_name[k];}
        double P[12];
        for (int k = 0; k < 12; ++k) { fin >> P[k]; }
        std::shared_ptr<Camera> camera = std::make_shared<Camera>(P[0], P[5], P[2], P[6], P[3]);
        cameras_.push_back(camera);
    }
    fin.close();
    initialized_ = true;
    return true;
}

void System::Run() {

    std::shared_ptr<Matcher> matcher = std::make_shared<Matcher>();
    std::shared_ptr<Tracker> tracker = std::make_shared<Tracker>();
    std::shared_ptr<Estimation> estimation = std::make_shared<Estimation>();
    std::shared_ptr<Map> map = std::make_shared<Map>();

    std::shared_ptr<Triangulator> triangulator = std::make_shared<Triangulator>(cameras_[0], cameras_[1]);
    triangulator->setMap(map);

    std::shared_ptr<Backend> backend = std::make_shared<Backend>();
    backend->setCameras(cameras_[0], cameras_[1]);
    backend->setMap(map);

    std::shared_ptr<Frontend> frontend = std::make_shared<Frontend>();
    frontend->setCameras(cameras_[0], cameras_[1]);
    frontend->setMap(map);
    frontend->setMatcher(matcher);
    frontend->setTracker(tracker);
    frontend->setTriangulator(triangulator);
    frontend->setEstimation(estimation);
    frontend->setBackend(backend);

    loadGroundTruthPoses();

    cv_bridge::CvImage cv_bridge;
    std::shared_ptr<Sequence::StereoPair> prev_element = nullptr;
    for (std::shared_ptr<Sequence::StereoPair> element : sequence_->elements_)
    {
        if (!rclcpp::ok()) { break; }

        if(prev_element) {
            const auto delay_seconds = element->timestamp_ - prev_element->timestamp_;
            if (0.0 < delay_seconds) {
                const auto  microseconds = static_cast<unsigned int>(delay_seconds * 1e6);
                std::this_thread::sleep_for(std::chrono::microseconds(microseconds));
            }
        }

        cv::Mat image_00
            = cv::imread(element->image_00_, cv::IMREAD_GRAYSCALE);
        sensor_msgs::msg::Image::SharedPtr image_msg_00
            = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", image_00).toImageMsg();
        image_msg_00->header.frame_id
            = "base_link";

        cv::Mat image_01
                = cv::imread(element->image_01_, cv::IMREAD_GRAYSCALE);
        sensor_msgs::msg::Image::SharedPtr image_msg_01
                = cv_bridge::CvImage(std_msgs::msg::Header(), "mono8", image_01).toImageMsg();
        image_msg_01->header.frame_id
                = "base_link";

        frontend->pushback(image_00, image_01);
        Sophus::SE3d pose = frontend->getPose();

        publishLeftImage(image_msg_00);
        publishRightImage(image_msg_01);
        publishPose(pose);

        visualizeContext(frontend->getContext());

        executor_.spin_some();
    }

    backend->terminate();
}

void System::publishLeftImage(const sensor_msgs::msg::Image::ConstSharedPtr &image) {

    sensor_msgs::msg::CameraInfo::SharedPtr
        camera_info_msg = std::make_shared<sensor_msgs::msg::CameraInfo>();
    camera_info_msg->header.frame_id
        = image->header.frame_id;

    image_pub_00_.publish(image, camera_info_msg);
}

void System::publishRightImage(const sensor_msgs::msg::Image::ConstSharedPtr &image) {

    sensor_msgs::msg::CameraInfo::SharedPtr
            camera_info_msg = std::make_shared<sensor_msgs::msg::CameraInfo>();
    camera_info_msg->header.frame_id
            = image->header.frame_id;

    image_pub_01_.publish(image, camera_info_msg);
}

void System::publishPose(Sophus::SE3d pose) {

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.frame_id
        = "base_link";

    pose_msg.pose.position.x = pose.translation().x();
    pose_msg.pose.position.y = pose.translation().z();
    pose_msg.pose.position.z = pose.translation().y();

    pose_msg.pose.orientation.x = 0.0;
    pose_msg.pose.orientation.y = 0.0;
    pose_msg.pose.orientation.z = 0.0;
    pose_msg.pose.orientation.w = 0.0;

    pose_pub_->publish(pose_msg);

    path_msg_.header.frame_id = pose_msg.header.frame_id;
    path_msg_.poses.emplace_back(pose_msg);
    path_publisher_->publish(path_msg_);
    path_publisher_truth_->publish(path_msg_truth_);
}

void System::visualizeContext(const Context& context){

    cv::Mat kpts_img;Visualization::prepareKeypointsVisual(context, kpts_img);
    cv_bridge::CvImagePtr cv_ptr_kpts(new cv_bridge::CvImage);
    cv_ptr_kpts->encoding = "rgb8";
    cv_ptr_kpts->header.frame_id = "base_link";
    cv_ptr_kpts->image = kpts_img;
    image_pub_keypoints_.publish(cv_ptr_kpts->toImageMsg());

    cv::Mat feat_img;
    Visualization::prepareFeaturesVisual(context, feat_img);
    cv_bridge::CvImagePtr cv_ptr_feats(new cv_bridge::CvImage);
    cv_ptr_feats->encoding = "rgb8";
    cv_ptr_feats->header.frame_id = "base_link";
    cv_ptr_feats->image = feat_img;
    image_pub_features_.publish(cv_ptr_feats->toImageMsg());

    cv::Mat flow_img;
    Visualization::prepareOpticalFlowVisual(context, flow_img);
    cv_bridge::CvImagePtr cv_ptr_flow(new cv_bridge::CvImage);
    cv_ptr_flow->encoding = "rgb8";
    cv_ptr_flow->header.frame_id = "base_link";
    cv_ptr_flow->image = flow_img;
    image_pub_optical_flow_.publish(cv_ptr_flow->toImageMsg());

}

void System::loadGroundTruthPoses() {

    std::vector<cv::Mat> poses;

    std::ifstream file;
    file.open(poses_file_);
    if (!file) {
        throw std::runtime_error("Could not load ground truth poses file: " + poses_file_);
    }
    poses.clear();
    std::string  line;
    while (std::getline(file, line)) {
        std::istringstream input(line);
        cv::Mat pose = cv::Mat_<double>(3, 4);
        input >> pose.at<double>(0);
        input >> pose.at<double>(1);
        input >> pose.at<double>(2);
        input >> pose.at<double>(3);
        input >> pose.at<double>(4);
        input >> pose.at<double>(5);
        input >> pose.at<double>(6);
        input >> pose.at<double>(7);
        input >> pose.at<double>(8);
        input >> pose.at<double>(9);
        input >> pose.at<double>(10);
        input >> pose.at<double>(11);

        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.frame_id
                = "base_link";

        pose_msg.pose.position.x = pose.at<double>(3);
        pose_msg.pose.position.y = pose.at<double>(11);
        pose_msg.pose.position.z = pose.at<double>(7);

        pose_msg.pose.orientation.x = 0.0;
        pose_msg.pose.orientation.y = 0.0;
        pose_msg.pose.orientation.z = 0.0;
        pose_msg.pose.orientation.w = 0.0;

        path_msg_truth_.header.frame_id = pose_msg.header.frame_id;
        path_msg_truth_.poses.emplace_back(pose_msg);
    }
    file.close();
}