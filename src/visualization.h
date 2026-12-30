#ifndef STEREO_VIEWER_H
#define STEREO_VIEWER_H

#include <memory>
#include <fstream>
#include "sophus/se3.hpp"
#include "sensor/frame.h"
#include "context.h"

struct Visualization {
    static void prepareKeypointsVisual(const Context &context, cv::Mat& output_image);
    static void prepareFeaturesVisual(const Context &context, cv::Mat& output_image);
    static void prepareOpticalFlowVisual(const Context &context, cv::Mat& output_image);
};
#endif //STEREO_VIEWER_H
