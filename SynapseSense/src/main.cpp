#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_TinyUSB.h>
#include "classifier.h"
#include "synapsense_ble.h"
MotionClassifier classifier;
#define SAMPLING_RATE 50
#define IMU_I2C_ADDRS 0x6A

const uint32_t sample_period = (1000000/SAMPLING_RATE) ; // (microseconds)
const uint32_t window = 4 ; // length of time (s) for collecting data for classification
const uint32_t num_samples = window * SAMPLING_RATE; // num of samples to collect for classification

Sample buffer[num_samples]; // buffer for storing samples
uint32_t writeIdx = 0; // index for writing to buffer
uint32_t sampleCount = 0; // num of samples collected

void SetupIO(); // IMU 
bool SetupIMU(); // IMU regs
void acquireSample(); // IMU data

void setup() {
  Serial.begin(115200); // 115200 baud rate
  pinMode(LED_BLUE, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  digitalWrite(LED_BLUE, HIGH);  // off
  digitalWrite(LED_RED, HIGH);   // off
  SetupIO();
  Wire1.begin();
  if (!SetupIMU()) {
    Serial.println("**** Failed to Initialize IMU ****");
    while (1);
  }
  Serial.println("**** IMU Initialized ****");
  SetupBLE();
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
  static uint32_t eventId = 0;
  static uint32_t startedMs = 0;
  static float strongestSwingG = 0;
  static uint32_t strongestTimeMs = 0;
  static float strongestWindowHz = 0;
  
  static uint32_t lastNotificationMs = 0;
  const uint32_t notificationInterval = 5000;

  const bool wasActive = classifier.active();
  const uint32_t previousWindow = classifier.windowNumber();

  if (classifier.update(buffer, writeIdx, sampleCount)) {
      ++eventId;
      startedMs = millis();
      strongestSwingG = 0;

      lastNotificationMs = startedMs;

      Serial.println("Repeated motion detected");

      // Send initial alert immediately
      sendSeizureAlert(0);
  }

  // Send duration updates while event is active
  if (classifier.active()) {
      uint32_t now = millis();

      if (now - lastNotificationMs >= notificationInterval) {

          sendSeizureAlert(now - startedMs);

          lastNotificationMs = now;
      }
  }

  // A new four-second window passed the motion checks.
  if (classifier.windowNumber() != previousWindow) 
  {
    const MotionWindow& w = classifier.lastWindow();
    const uint32_t ageUs = micros() - w.peakTimeUs;
    const uint32_t peakMs = millis() - ageUs / 1000;

    // Save the strongest swing across all flagged windows in this event.
    if (w.peakAccelG > strongestSwingG) {
      strongestSwingG = w.peakAccelG;
      strongestTimeMs = peakMs;
      strongestWindowHz = w.peakCount ? w.peaks[0].hz : 0;
    }

    Serial.print("event=");
    Serial.print(eventId);
    Serial.print(" axis=");
    Serial.print("XYZ"[w.axis]);
    Serial.print(" peak_ms=");
    Serial.print(peakMs);
    Serial.print(" peak_g=");
    Serial.print(w.peakAccelG, 3);

    for (size_t i = 0; i < w.peakCount; ++i) 
    {
      Serial.print(" | bin=");
      Serial.print(w.peaks[i].bin);
      Serial.print(" hz=");
      Serial.print(w.peaks[i].hz, 2);
      Serial.print(" amp_g=");
      Serial.print(w.peaks[i].amplitudeG, 3);
    }
    Serial.println();
  }

  // Print one summary when the alert ends.
  if (wasActive && !classifier.active()) {
    const uint32_t durationMs = millis() - startedMs;

    Serial.print("event_end=");
    Serial.print(eventId);
    Serial.print(" duration_ms=");
    Serial.print(durationMs);
    Serial.print(" strongest_g=");
    Serial.print(strongestSwingG, 3);
    Serial.print(" peak_ms=");
    Serial.print(strongestTimeMs);
    Serial.print(" rhythm_at_peak_hz=");
    Serial.println(strongestWindowHz, 2);
    sendSeizureEnd(durationMs);
  }

  static unsigned int ledSamples = 0;
  ledSamples = (ledSamples + 1) % SAMPLING_RATE;
// Blink blue while monitoring. Show solid red when repeated motion is detected.
  if (classifier.active()) {
    digitalWrite(LED_BLUE, HIGH);  // blue off
    digitalWrite(LED_RED, LOW);    // red on
  } else {
    digitalWrite(LED_RED, HIGH);   // red off
    digitalWrite(LED_BLUE, ledSamples < SAMPLING_RATE / 2 ? LOW : HIGH);
  }
  // Show that sensor readings are coming in
  static unsigned int readings = 0;
  if (++readings == SAMPLING_RATE) {
    readings = 0;
    Serial.print("Live accel (g): ");
    Serial.print(sample.ax, 2);
    Serial.print(", ");
    Serial.print(sample.ay, 2);
    Serial.print(", ");
    Serial.println(sample.az, 2);
  }
}
