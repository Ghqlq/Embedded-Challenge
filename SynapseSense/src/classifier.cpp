#include "classifier.h"
#include <cmath>
#include <arduinoFFT.h>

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

void measurePeaks(const Sample* buffer, size_t oldest, int axis,
                  float baseline, MotionWindow& result) {
    constexpr size_t fftSize = 256;
    static_assert(WINDOW_SAMPLES <= fftSize, "Window too long for FFT");

    static float real[fftSize];
    static float imag[fftSize];
    static float weights[WINDOW_SAMPLES];
    static float weightSum = 0;
    static ArduinoFFT<float> fft(real, imag, fftSize, SAMPLE_RATE_HZ);

    // Calculate the Hann window once. It softens the ends of the recording.
    if (weightSum == 0) {
        for (size_t i = 0; i < WINDOW_SAMPLES; ++i) {
            const float angle = 6.2831853f * i / (WINDOW_SAMPLES - 1);
            weights[i] = 0.5f - 0.5f * std::cos(angle);
            weightSum += weights[i];
        }
    }

    result = {};
    result.axis = axis;

    // Use the 200 real readings and fill the last 56 entries with zeros.
    for (size_t i = 0; i < fftSize; ++i) {
        real[i] = 0;
        imag[i] = 0;
        if (i >= WINDOW_SAMPLES) continue;

        const Sample& s = buffer[(oldest + i) % WINDOW_SAMPLES];
        const float change = acceleration(s, axis) - baseline;
        const float swingG = std::fabs(change);

        if (swingG > result.peakAccelG) {
            result.peakAccelG = swingG;
            result.peakTimeUs = s.timestamp;
        }

        real[i] = change * weights[i];
    }

    fft.compute(FFTDirection::Forward);
    fft.complexToMagnitude();

    // Compare each frequency bin with its neighbors.
    for (size_t bin = 1; bin < fftSize / 2; ++bin) {
        if (real[bin] <= real[bin - 1] || real[bin] < real[bin + 1]) {
            continue;
        }

        const float hz = static_cast<float>(bin * SAMPLE_RATE_HZ) / fftSize;
        const float amplitudeG = 2.0f * real[bin] / weightSum;

        // Keep the three strongest local peaks.
        size_t pos = 0;
        while (pos < result.peakCount &&
               result.peaks[pos].amplitudeG >= amplitudeG) {
            ++pos;
        }
        if (pos == 3) continue;

        if (result.peakCount < 3) ++result.peakCount;
        for (size_t j = result.peakCount - 1; j > pos; --j) {
            result.peaks[j] = result.peaks[j - 1];
        }

        result.peaks[pos] = {static_cast<uint16_t>(bin), hz, amplitudeG};
    }
}
}

bool hasRepeatedMotion(const Sample* buffer, size_t count, size_t oldest, MotionWindow* result) 
    {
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
    if (variance > allowedSpread * allowedSpread) return false;

    if (result != nullptr) {
        measurePeaks(buffer, oldest, strongestAxis, baseline, *result);
}
return true;}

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

if (hasRepeatedMotion(buffer, sampleCount, writeIdx, &windowResult)) 
    {
        ++windowsLogged;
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
