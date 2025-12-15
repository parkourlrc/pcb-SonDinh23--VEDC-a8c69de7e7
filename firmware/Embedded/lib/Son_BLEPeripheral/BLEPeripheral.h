#pragma once

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <NimBLEAdvertising.h>
#include "BLEServiceManager.h"
#include "BLEInformation.h"
#include "BLEController.h"
#include "WearableSensor.h"

#define WEARABLE_INFORMATION_SERVICE_UUID       "514bd5a1-1ef9-49c8-b569-127a84896d20"
#define WEARABLE_CONTROLLER_SERVICE_UUID        "f7df671a-cc50-4e73-a3d2-314e53895150"

#define ESP_BD_ADDR_LEN 6

#define ADV_MAX_LENGTH      BLE_HS_ADV_MAX_SZ 
#define ADV_DATA_LENGTH     15
#define ADV_NAME_LENGTH     ADV_MAX_LENGTH - ADV_DATA_LENGTH

#define TIME_CONNECT   60000

class BLEPeripheral: public NimBLEServerCallbacks  {
    public:
        BLEPeripheral(WearableSensor &pWearableSensor);
        ~BLEPeripheral();

        void begin();

        void setupAdvertising();
        void startAdvertising();
        void stopAdvertising();

        void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo);
        void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason);
        void onMTUChange(uint16_t MTU, NimBLEConnInfo& connInfo);

        void notifyData(mode_wearable_sensor_t mode);
        void notifyBattery(uint8_t battery);

        bool waitConnect(uint8_t _pinTurnOff, uint16_t _checkTimeWakeup);
        bool isOnOTA();

        uint8_t getCountDevice();

        bool stateConnect = false;

    private:
        double distance;
        char name[ADV_NAME_LENGTH - 1];
    
        BLEInformation* informationService;
        BLEController* controllerService;
        
        NimBLEServer *server;
        WearableSensor& wearableSensor;
    
        void setPower();
        void startServer();
};

