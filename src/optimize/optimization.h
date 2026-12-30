#ifndef VISUAL_SLAM_BA_CERES_H
#define VISUAL_SLAM_BA_CERES_H

#include <sophus/ceres_manifold.hpp>
#include <sophus/se3.hpp>
#include <map/map.h>

class Optimization {
public:
    void optimize(Map::KeyframesType keyframes, Map::LandmarksType landmarks, const cv::Mat &K);
};

class ReprojectionError {
public:
    ReprojectionError(double observed_x, double observed_y, const Eigen::Matrix3d& intrinsics) :
            observed_x_{observed_x}, observed_y_{observed_y}, intrinsics_{intrinsics} {}

    template <typename T>
    bool operator()(const T* const extrinsics, const T* const point, T* residuals) const
    {
        Sophus::SE3d se3;
        for(int i = 0; i < 7; ++i)
            se3.data()[i] = extrinsics[i];

        Eigen::Vector4d vec {point[0], point[1], point[2], 1.0};
        Eigen::Vector4d p = se3.matrix() * vec;

        T predicted_x = p[0] / p[2] * intrinsics_(0, 0) + intrinsics_(0, 2);
        T predicted_y = p[1] / p[2] * intrinsics_(1, 1) + intrinsics_(1, 2);

        residuals[0] = predicted_x - T(observed_x_);
        residuals[1] = predicted_y - T(observed_y_);

        return true;
    }

private:
    double observed_x_, observed_y_;
    const Eigen::Matrix3d intrinsics_;
};

#endif //VISUAL_SLAM_BA_CERES_H
