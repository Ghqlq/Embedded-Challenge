#pragma once

#include <stddef.h>
#include <stdint.h>

constexpr size_t SAMPLE_RATE_HZ = 50;
constexpr size_t WINDOW_SECONDS = 4;
constexpr size_t WINDOW_SAMPLES = SAMPLE_RATE_HZ * WINDOW_SECONDS;
constexpr uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE_HZ;

struct Sample {
    uint32_t timestamp;  // micros()
    float ax, ay, az;    // g
    float gx, gy, gz;    // degrees per second
};
