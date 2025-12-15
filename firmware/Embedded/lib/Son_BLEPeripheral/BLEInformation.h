#pragma once

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include "SPIFFS.h"
#include <FS.h>
#include <Update.h>

#include "esp_ota_ops.h"
#include "esp_task_wdt.h"
#include "BLEServiceManager.h"
#include "WearableSensor.h"

#define OTA_CHAR_UUID                 "514bd5a1-1ef9-49c8-b569-127a84896d21"
#define NAME_CHAR_UUID                "514bd5a1-1ef9-49c8-b569-127a84896d22"
#define HARDWARE_CHAR_UUID            "514bd5a1-1ef9-49c8-b569-127a84896d23"

#define UPDATE_START_MSG    "START_OTA"
#define UPDATE_END_MSG      "END_OTA"

#define VERSION             "0.1"
#define INIT_NAME           "MyoBiology"
#define INIT_HARDWARE		"VEDC"

#define MAX_VERSION_LENGTH          10
#define MAX_NAME_LENGTH             30
#define MAX_HARDWARE_LENGTH         30

class BLEInformation:   public BLEServiceManager<3> {
    public:
        BLEInformation(NimBLEService* service, WearableSensor& pWearableSensor);
        virtual void begin();

        const char* getName();
        const char* getHardware();
        const char* getVersion();

        bool isOnOTA();
		void resetOTA();
    private:
        /* data */
        Preferences pref;
        WearableSensor& wearableSensor;

        char version[MAX_VERSION_LENGTH + 1];
		char name[MAX_NAME_LENGTH + 1];
		char hardware[MAX_HARDWARE_LENGTH +1];

        bool updateInProgress = false;
		esp_ota_handle_t otaHandler = 0;
		uint32_t packageCounter = 0;

        void onReadOTA(NimBLECharacteristic* pChar);
		void onWriteOTA(NimBLECharacteristic* pChar);
		void onNotifyOTA(uint32_t stateOTA);

		void onReadName(NimBLECharacteristic* pChar);
		void onWriteName(NimBLECharacteristic* pChar);
        
        void onReadHardware(NimBLECharacteristic* pChar);
		void onWriteHardware(NimBLECharacteristic* pChar);

        void getStringPref(Preferences& p, const char* key, char* data, size_t maxLen, const char* defaultVal);
        

};



