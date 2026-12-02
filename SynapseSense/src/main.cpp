#include <Arduino.h>
#include <LSM6DS3.h>
#include <Wire.h>
#define SAMPLING_RATE 50

LSM6DS3 imu(I2C_MODE, 0x6A); // I2C device, address 0x6A

uint32_t sample_period = (1/SAMPLING_RATE) * 1000000 ; // (microseconds)
uint32_t window = 4 ; // length of time (s) for collecting data for classification
uint32_t num_samples = window * SAMPLING_RATE; // num of samples to collect for classification

struct Sample { 
  uint32_t timestamp;
  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;
};

Sample buffer[num_samples]; // buffer for storing samples
uint32_t writeIdx = 0; // index for writing to buffer
uint32_t sampleCount = 0; // num of samples collected

void setup() {
  Serial.begin(115200); // serial comm w/ 115200 baud rate
  imu.settings.accelSampleRate = LSM6DS3::ACCEL_RATE_104_HZ; // accel ODR 
  imu.settings.gyroSampleRate = LSM6DS3::GYRO_RATE_104_HZ; // gyro ODR
  imu.setAccelRange(LSM6DS3::ACCEL_RANGE_8G); // accel range +/-8g
  imu.setGyroRange(LSM6DS3::GYRO_RANGE_2000DPS); // gyro range +/-2000dps

  if (imu.begin() != 0) {
    Serial.println("**** Failed to Initialize IMU ****");
    while (1);
  }
  Serial.println("**** IMU Initialized ****");
}

void loop() {
  if (sampleCount == 0){
    acquireSample();
    return;
  }
  uint32_t lastIdx = (writeIdx + window -1)%num_samples; // idx of last sample written to buffer
  uint32_t elapsed = micros() - buffer[lastIdx].timestamp; // time since last sample
  if (elapsed >= sample_period) { // if enough time has passed
    acquireSample();
  }
}

void acquireSample(){
  Sample sample;
  sample.timestamp = micros();
  sample.ax = imu.readFloatAccelX();
  sample.ay = imu.readFloatAccelY();
  sample.az = imu.readFloatAccelZ();
  sample.gx = imu.readFloatGyroX();
  sample.gy = imu.readFloatGyroY();
  sample.gz = imu.readFloatGyroZ();

  buffer[writeIdx] = sample;
  writeIdx = (writeIdx + 1) % num_samples;
  if (sampleCount < num_samples){
    sampleCount++;
  }
}
