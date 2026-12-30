#ifndef STEREO_TRACKER_H
#define STEREO_TRACKER_H

#include <memory>
#include "context.h"

struct Frame;
class Tracker {
public:
Tracker() {}
void track(Context &context);
};

#endif //STEREO_TRACKER_H
