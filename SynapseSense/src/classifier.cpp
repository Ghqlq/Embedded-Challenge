#include "classifier.h"
#include <cmath>

namespace {
constexpr float SWING_G = 0.30f;
constexpr int MIN_SWITCHES = 3;       // per second
constexpr int MAX_SWITCHES = 12;
constexpr float MAX_GAP_SPREAD = 0.40f;  // fraction of the average time between swings
constexpr size_t CHECK_EVERY = SAMPLE_RATE_HZ / 2;

float acceleration(const Sample& sample, int axis) {
    if (axis == 0) return sample.ax;
    if (axis == 1) return sample.ay;
    return sample.az;
}
}

bool hasRepeatedMotion(const Sample* buffer, size_t count, size_t oldest) {
    if (buffer == nullptr || count != WINDOW_SAMPLES || oldest >= count) {
        return false;
    }

    float sum[3] = {};
    float sumSquares[3] = {};
    uint32_t lastTime = buffer[oldest].timestamp;

    for (size_t i = 0; i < count; ++i) {
        const Sample& s = buffer[(oldest + i) % count];
        const uint32_t gap = s.timestamp - lastTime;
        if (i > 0 && (gap < SAMPLE_PERIOD_US / 2 || gap > SAMPLE_PERIOD_US * 3 / 2)) {
            return false;  // These readings don't make one continuous window.
        }
        lastTime = s.timestamp;

        for (int axis = 0; axis < 3; ++axis) {
            const float value = acceleration(s, axis);
            if (!std::isfinite(value)) return false;
            sum[axis] += value;
            sumSquares[axis] += value * value;
        }
    }

    // Pick the axis with the most movement around its own average.
    int strongestAxis = 0;
    float baseline = 0.0f;
    float largestVariance = -1.0f;
    for (int axis = 0; axis < 3; ++axis) {
        const float mean = sum[axis] / count;
        const float variance = sumSquares[axis] / count - mean * mean;
        if (variance > largestVariance) {
            largestVariance = variance;
            strongestAxis = axis;
            baseline = mean;
        }
    }

    int switches[WINDOW_SECONDS] = {};
    int lastSide = 0;
    int totalSwitches = 0;
    uint32_t lastSwitchTime = 0;
    float gapSum = 0.0f;
    float gapSquares = 0.0f;

    for (size_t i = 0; i < count; ++i) {
        const Sample& s = buffer[(oldest + i) % count];
        const float change = acceleration(s, strongestAxis) - baseline;
        int side;
        if (change >= SWING_G) side = 1;
        else if (change <= -SWING_G) side = -1;
        else continue;

        if (lastSide != 0 && side != lastSide) {
            ++switches[i / SAMPLE_RATE_HZ];
            if (totalSwitches > 0) {
                const float gapMs = (s.timestamp - lastSwitchTime) / 1000.0f;
                gapSum += gapMs;
                gapSquares += gapMs * gapMs;
            }
            lastSwitchTime = s.timestamp;
            ++totalSwitches;
        }
        lastSide = side;
    }

    // Check that the swings lasted through all four seconds.
    for (int n : switches) {
        if (n < MIN_SWITCHES || n > MAX_SWITCHES) return false;
    }

    // Check how evenly spaced the swings were.
    const int gapCount = totalSwitches - 1;
    const float meanGap = gapSum / gapCount;
    const float variance = gapSquares / gapCount - meanGap * meanGap;
    const float allowedSpread = MAX_GAP_SPREAD * meanGap;
    return variance <= allowedSpread * allowedSpread;
}

bool MotionClassifier::update(const Sample* buffer, size_t writeIdx, size_t sampleCount) {
    if (buffer == nullptr || sampleCount != WINDOW_SAMPLES || writeIdx >= WINDOW_SAMPLES) {
        reset();
        return false;
    }
    if (skipSamples > 0) {
        --skipSamples;
        return false;
    }
    skipSamples = CHECK_EVERY - 1;

    if (hasRepeatedMotion(buffer, sampleCount, writeIdx)) {
        clearWindows = 0;
        const bool justStarted = !inEvent;
        inEvent = true;
        return justStarted;
    }

    if (inEvent && ++clearWindows >= 3) inEvent = false;
    return false;
}

void MotionClassifier::reset() {
    inEvent = false;
    skipSamples = 0;
    clearWindows = 0;
}
