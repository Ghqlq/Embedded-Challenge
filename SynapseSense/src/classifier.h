#pragma once

#include "sample.h"

// oldest is 0 for a straight array, or writeIdx for a full circular buffer.
bool hasRepeatedMotion(const Sample* buffer, size_t count, size_t oldest = 0);

class MotionClassifier {
public:
    // Call once after each new sample. True means a new event just started.
    bool update(const Sample* buffer, size_t writeIdx, size_t sampleCount);
    bool active() const { return inEvent; }
    void reset();

private:
    bool inEvent = false;
    size_t skipSamples = 0;
    unsigned int clearWindows = 0;
};
