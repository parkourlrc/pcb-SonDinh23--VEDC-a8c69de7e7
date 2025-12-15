#pragma once

#include <NimBLEDevice.h>
#include <Preferences.h>
#include <FS.h>
#include <Update.h>
#include "SPIFFS.h"
#include "BLEServiceManager.h"
#include "WearableSensor.h"

#define MODE_CHAR_UUID                  "f7df671a-cc50-4e73-a3d2-314e53895151"
#define EMG_IMU_CHAR_UUID               "f7df671a-cc50-4e73-a3d2-314e53895152"
#define ECG_CHAR_UUID                   "f7df671a-cc50-4e73-a3d2-314e53895153"
#define PPG_CHAR_UUID                   "f7df671a-cc50-4e73-a3d2-314e53895154"
#define ALL_SENSOR_CHAR_UUID            "f7df671a-cc50-4e73-a3d2-314e53895155"
#define BATTERY_CHAR_UUID               "f7df671a-cc50-4e73-a3d2-314e53895156"

class BLEController: public BLEServiceManager<6> {
    public:
        BLEController(NimBLEService* service, WearableSensor& pWearableSensor);
        ~BLEController();
        virtual void begin();

        void onNotifyEMG_IMU(void);
        void onNotifyECG(void);
        void onNotifyPPG(void);
        void onNotifyBattery(uint8_t battery);

        uint8_t getModeReadSensor();
    private:
        Preferences pref;
        mode_wearable_sensor_t mode = MODE_WEARABLE_NONE;
        uint8_t batteryPercent = 0;
        WearableSensor& wearableSensor;
        
        void onReadMode(NimBLECharacteristic* pChar);
		void onWriteMode(NimBLECharacteristic* pChar);	

        void onReadEMG_IMU(NimBLECharacteristic* pChar);

        void onReadECG(NimBLECharacteristic* pChar);

        void onReadPPG(NimBLECharacteristic* pChar);

        void onReadBattery(NimBLECharacteristic* pChar);

        void getStringPref(Preferences& p, const char* key, char* data, size_t maxLen, const char* defaultVal);
};

