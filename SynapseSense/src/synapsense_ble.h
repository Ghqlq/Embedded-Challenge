#ifndef SYNAPSENSE_BLE_H
#define SYNAPSENSE_BLE_H

#include <stdint.h>

void SetupBLE();

bool sendBLEMessage(const char* message);

bool sendSeizureAlert(uint32_t durationMs);

bool sendSeizureEnd(uint32_t durationMs);

#endif