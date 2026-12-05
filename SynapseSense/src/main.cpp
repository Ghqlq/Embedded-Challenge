#include <Arduino.h>
#include <Wire.h>
#define SAMPLING_RATE 50
#define IMU_I2C_ADDRS 0x6A

const uint32_t sample_period = (1000000/SAMPLING_RATE) ; // (microseconds)
const uint32_t window = 4 ; // length of time (s) for collecting data for classification
const uint32_t num_samples = window * SAMPLING_RATE; // num of samples to collect for classification
uint32_t sampleSince = 0; // new samples since last classification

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

void SetupIO(); // IMU 
bool SetupIMU(); // IMU regs
void acquireSample(); // IMU data
void classifyWindow(); // classification

void setup() {
  Serial.begin(115200); // 115200 baud rate
  SetupIO();
  Wire1.begin();
  if (!SetupIMU()) {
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
  uint32_t lastIdx = (writeIdx + num_samples -1)%num_samples; // idx of last sample written to buffer
  uint32_t elapsed = micros() - buffer[lastIdx].timestamp; // time since last sample
  if (elapsed >= sample_period) { // if enough time passed
    acquireSample();
  }
}

void SetupIO() {
  NRF_P1->PIN_CNF[8] = (1 << 0) |  // IMU power pin set as o/p
                       (1 << 1) |  // disconnect i/p buffer
                       (3 << 8);   // high drive
                       // SENSE = disabled, 0

  NRF_P1->OUTSET = (1 << 8); // IMU power pin set 
  delay(10);
}

bool SetupIMU() {
  Wire1.beginTransmission(IMU_I2C_ADDRS);
  Wire1.write(0x0F); // Who_am_i
  Wire1.endTransmission();
  Wire1.requestFrom(IMU_I2C_ADDRS, 1);
  if (Wire1.read() != 0x6A) return false; // if not IMU
  
  Wire1.beginTransmission(IMU_I2C_ADDRS);
  Wire1.write(0x12); // CTRL3_C
  Wire1.write(0b01000100); // Set BDU & IF_INC
  Wire1.endTransmission();

  Wire1.beginTransmission(IMU_I2C_ADDRS);
  Wire1.write(0x10); // CTRL1_XL : accel
  Wire1.write(0b01001100); // ODR = 104Hz, FS = +/-8g
  Wire1.endTransmission();

  Wire1.beginTransmission(IMU_I2C_ADDRS);
  Wire1.write(0x11); // CTRL2_G : gyro
  Wire1.write(0b01001100); // ODR = 104Hz, FS = +/-2000dps
  Wire1.endTransmission();

  return true;
}

void acquireSample(){
  Wire1.beginTransmission(IMU_I2C_ADDRS);
  Wire1.write(0x1E); // STATUS_REG
  Wire1.endTransmission();
  Wire1.requestFrom(IMU_I2C_ADDRS, 1);
  if ((Wire1.read() & 0x03) != 0x03) return; // accel & gyro ready

  Sample sample;
  sample.timestamp = micros();

  Wire1.beginTransmission(IMU_I2C_ADDRS);
  Wire1.write(0x22); //start addrs: OUTX_L_G 
  Wire1.endTransmission();
  Wire1.requestFrom(IMU_I2C_ADDRS, 12); // auto increment till 0x2D

  uint8_t MSB, LSB;

  // Gyro
  LSB = Wire1.read();
  MSB = Wire1.read();
  int16_t rawGx = ((uint16_t)MSB << 8) | LSB;
  LSB = Wire1.read();
  MSB = Wire1.read();
  int16_t rawGy = ((uint16_t)MSB << 8) | LSB;
  LSB = Wire1.read();
  MSB = Wire1.read();
  int16_t rawGz = ((uint16_t)MSB << 8) | LSB;

  // Accelero
  LSB = Wire1.read();
  MSB = Wire1.read();
  int16_t rawAx = ((uint16_t)MSB << 8) | LSB;
  LSB = Wire1.read();
  MSB = Wire1.read();
  int16_t rawAy = ((uint16_t)MSB << 8) | LSB;
  LSB = Wire1.read();
  MSB = Wire1.read();
  int16_t rawAz = ((uint16_t)MSB << 8) | LSB;

  sample.ax = (float)rawAx * 0.000244; // (g)
  sample.ay = (float)rawAy * 0.000244; 
  sample.az = (float)rawAz * 0.000244; 
  sample.gx = (float)rawGx * 0.07; // (dps)
  sample.gy = (float)rawGy * 0.07; 
  sample.gz = (float)rawGz * 0.07; 

  // storing
  buffer[writeIdx] = sample;
  writeIdx = (writeIdx + 1) % num_samples;
  if (sampleCount < num_samples){
    sampleCount++;
  }
  //Overlapping window
  sampleSince++;
  // if buffer full & enough samples collected
  if ((sampleCount == num_samples) && (sampleSince >= SAMPLING_RATE)){ 
    classifyWindow();
    sampleSince = 0;
  }
}

void classifyWindow() {
 // deliverable 4
}