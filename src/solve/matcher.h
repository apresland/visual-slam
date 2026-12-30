#ifndef STEREO_MATCHER_H
#define STEREO_MATCHER_H

#include <opencv2/opencv.hpp>
#include "context.h"
#include <sensor/frame.h>

class Matcher {
public:
    Matcher() {}
    void match_stereo(Context &context);
    void match_quadro(Context &context);
};

#endif //STEREO_MATCHER_H
