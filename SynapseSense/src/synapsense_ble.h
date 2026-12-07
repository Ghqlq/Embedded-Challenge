#ifndef SYNAPSENSE_BLE_H
#define SYNAPSENSE_BLE_H

void SetupBLE();
bool sendBLEMessage(const char* message);
bool sendSeizureAlert();

#endif