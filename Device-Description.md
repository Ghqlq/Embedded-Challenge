# SynapseSense 

## Description 
The device is a wearable prototype that recognizes motion patterns associated with tonic-clonic seizures. It consists of a XIAO nRF52840 Sense microcontroller board with an inertial measurement unit and Bluetooth connectivity, LED light indicators, and an external LiPo battery to power the device. 

The device is configured to continuously collect data at a sampling frequency of 50Hz. The data collected are the acceleration and the angular velocity of wrist movements along the three axes, as well as timestamps of each sample. The collected data is processed over 4-second windows containing 200 samples, and is utilized to identify tonic-clonic seizure-like motion patterns. The device sends a Bluetooth alert to a connected phone when the data meets the defined criteria for seizure-like motion.

## User Guide
Wear the device around the wrist and turn it on. Enable Bluetooth on the phone, then open the nRF Connect app and connect to the device, `SynapSense`.

- **Blue LED:** Monitoring in progress.
- **Red LED:** Seizure-like motion detected.

<p align="center">
  <img src="resources/watch.png" width="480">
</p>