
#include <Arduino.h>
#include <bluefruit.h>
#include <string.h>
#include <stdio.h>
#include "synapsense_ble.h"

static BLEService seizureService(0xFFF0);
static BLECharacteristic seizureAlert(0xFFF1);

static void connect_callback(uint16_t conn_handle) {
    Serial.println("BLE connected!");
}


static void disconnect_callback(uint16_t conn_handle,
                                uint8_t reason) {
    Serial.println("BLE disconnected!");
}

void SetupBLE() {

    // Initialize Bluetooth
    Bluefruit.autoConnLed(false);  // main.cpp controls the blue LED
    Bluefruit.begin();
    Bluefruit.setTxPower(4);
    Bluefruit.setName("SynapSense");

    Bluefruit.Periph.setConnectCallback(
        connect_callback
    );

    Bluefruit.Periph.setDisconnectCallback(
        disconnect_callback
    );

    // Initialize BLE service
    seizureService.begin();

    // Allow phone to read and receive notifications
    seizureAlert.setProperties(
        CHR_PROPS_READ | CHR_PROPS_NOTIFY
    );

    seizureAlert.setPermission(
        SECMODE_OPEN,
        SECMODE_NO_ACCESS
    );

    // Max length, 20 bytes
    seizureAlert.setMaxLen(20);
    seizureAlert.begin();

    // Initial characteristic value
    seizureAlert.write("READY", 5);

    // Configure
    Bluefruit.Advertising.addFlags(0x06);

    Bluefruit.Advertising.addTxPower();
    Bluefruit.Advertising.addService(seizureService);
    Bluefruit.ScanResponse.addName();

    Bluefruit.Advertising.restartOnDisconnect(true);

    Bluefruit.Advertising.setInterval(32, 244);
    Bluefruit.Advertising.setFastTimeout(30);

    Bluefruit.Advertising.start(0);

    Serial.println("**** BLE Initialized ****");
    Serial.println("Advertising as SynapSense");
}

bool sendBLEMessage(const char* message) {

    if (message == nullptr) {
        return false;
    }

    size_t length = strlen(message);

    if (length > 20 || length == 0) {
        Serial.println("Invalid BLE message length");
        return false;
    }


    seizureAlert.write(message, length);

    if (!Bluefruit.connected()) {
        Serial.println("BLE: No phone connected");
        return false;
    }

    if (!seizureAlert.notifyEnabled()) {
        Serial.println("BLE: Notifications not enabled");
        return false;
    }

    // Transmit notification
    bool sent = seizureAlert.notify(message, length);

    if (sent) {
        Serial.print("Notification sent: ");
        Serial.println(message);
    }
    else {
        Serial.println("Notification failed");
    }

    return sent;
}

// Send suspected seizure alert with timestamp
bool sendSeizureAlert() {

    char message[21];

    unsigned long eventTime = millis() / 1000;

    snprintf(message, sizeof(message),
             "SEIZURE? T=%lus", eventTime);

    return sendBLEMessage(message);
}
