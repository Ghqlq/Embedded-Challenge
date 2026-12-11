#pragma once

#include "sample.h"

struct MotionPeak {
    uint16_t bin;
    float hz;
    float amplitudeG;
};

struct MotionWindow {
    uint32_t peakTimeUs;
    float peakAccelG;
    uint8_t axis;          // 0 = x, 1 = y, 2 = z
    uint8_t peakCount;
    MotionPeak peaks[3];   // strongest frequency first
};

// oldest is the first sample to read from the circular buffer.
bool hasRepeatedMotion(const Sample* buffer, size_t count, size_t oldest = 0,
                       MotionWindow* result = nullptr);

class MotionClassifier {
public:
    // Returns true once when a new event starts.
    bool update(const Sample* buffer, size_t writeIdx, size_t sampleCount);
    bool active() const { return inEvent; }
    const MotionWindow& lastWindow() const { return windowResult; }
    uint32_t windowNumber() const { return windowsLogged; }
    void reset();

private:
    MotionWindow windowResult{};
    uint32_t windowsLogged = 0;
    bool inEvent = false;
    size_t skipSamples = 0;
    unsigned int clearWindows = 0;
};
